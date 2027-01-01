// SPDX-License-Identifier: GPL-2.0-only
/* AR9311 JPEG encoder: a V4L2 memory-to-memory device.
 *
 * The block is a Chips&Media JPU, as in the CODA9 (mainline's coda-jpeg.c); the
 * bring-up and the register order are the vendor's libmpp_service.so, confirmed
 * on a BETAFPV P1 Nano VRX. It encodes 4:2:0 baseline JPEG from NV12 or I420,
 * about 6 ms for 1920x1080. The block writes the scan (SOS to EOI, then up to 7
 * zero bytes); the driver puts the headers in front of it.
 *
 * Its reset and clock bits sit in words other drivers own as well (the codec
 * claims them), so they are mapped without requesting them and only this
 * block's bits are changed. The clock word's low half is the codec's running
 * clock: 16-bit writes to the upper half disturb it and hang the SoC, so it is
 * only ever written whole.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include "ar9311_jpeg_tables.h"

#define JPU_NAME		"ar9311-jpeg"

#define JPU_START		0x000
#define  JPU_START_PIC		BIT(0)
#define  JPU_START_RESET	BIT(1)
#define JPU_STATUS		0x004	/* written back to clear */
#define  JPU_DONE		BIT(0)
#define JPU_ERRMB		0x008
#define JPU_PIC_CTRL		0x010
#define  JPU_PIC_CTRL_ENCODE	0x2a98	/* the vendor's */
#define JPU_PIC_SIZE		0x014
#define JPU_MCU_INFO		0x018
#define  JPU_MCU_420		0x063a55	/* 6 blocks, 3 components: 2x2, 1x1, 1x1 */
#define JPU_ROT_INFO		0x01c
#define JPU_SCL_INFO		0x020
#define JPU_CLP_INFO		0x028
#define JPU_OP_INFO		0x02c
#define  JPU_OP_420		2
#define JPU_DPB_CONFIG		0x030
#define  JPU_DPB_INTERLEAVED	2	/* CbCr pairs */
#define JPU_BASE_Y		0x034
#define JPU_BASE_CB		0x038
#define JPU_BASE_CR		0x03c
#define JPU_STRIDE_Y		0x064
#define JPU_STRIDE_C		0x068
#define JPU_HUFF_CTRL		0x080
#define JPU_HUFF_DATA		0x088
#define JPU_QMAT_CTRL		0x090
#define JPU_QMAT_DATA		0x098
#define JPU_RST_INTVAL		0x0b0
#define JPU_GBU_CTRL		0x100
#define JPU_GBU_BT_PTR		0x110
#define JPU_GBU_WD_PTR		0x114
#define JPU_GBU_BBSR		0x140
#define JPU_GBU_BBER		0x144
#define JPU_GBU_BBIR		0x148
#define JPU_GBU_BBHR		0x14c
#define JPU_BBC_END		0x208
#define JPU_BBC_WR_PTR		0x20c
#define JPU_BBC_RD_PTR		0x210
#define JPU_BBC_EXT_ADDR	0x214
#define JPU_BBC_INT_ADDR	0x218
#define JPU_BBC_DATA_CNT	0x21c
#define JPU_BBC_CTRL		0x228
#define JPU_BBC_CUR_POS		0x22c
#define JPU_BBC_BASE		0x230
#define JPU_BBC_STRM_CTRL	0x234
#define  JPU_STRM_LIMIT		BIT(31)	/* stop after this many 256-byte pages */
#define JPU_BBC_FLUSH		0x238

/* Words shared with other blocks: this one's bits. */
#define CRG_JPEG		0x14
#define CRG_JPEG_RESET		(BIT(0) | BIT(1))	/* set = held */
#define ISO_A			0x04
#define ISO_A_JPEG		BIT(18)
#define ISO_B			0x14
#define ISO_B_JPEG		BIT(17)
#define CLK_JPEG_MASK		0xffff0000	/* low half: the codec's */
#define CLK_JPEG_300M		(0x0401u << 16)	/* the ADC PLL's 600 MHz / 2 */
#define CLK_JPEG_GATE		BIT(28)

#define JPU_MIN			32
#define JPU_MAX_W		1920
#define JPU_MAX_H		1088
#define JPU_TIMEOUT_MS		50	/* a 1080p picture takes 6-8 */
#define JPU_HEADER		640	/* 623 bytes of headers and a filler, 64-byte aligned */
#define JPU_HUFF_WORDS		(2 * 256 + 2 * 16)

struct jpu_fmt {
	u32 fourcc;
	u8 mem_planes;
	u8 planes;		/* 2: interleaved chroma */
};

static const struct jpu_fmt jpu_formats[] = {
	{ V4L2_PIX_FMT_NV12,    1, 2 },
	{ V4L2_PIX_FMT_YUV420,  1, 3 },
	{ V4L2_PIX_FMT_NV12M,   2, 2 },
	{ V4L2_PIX_FMT_YUV420M, 3, 3 },
};

struct jpu_dev {
	struct device *dev;
	void __iomem *regs, *crg, *iso, *clock;
	int irq;
	struct v4l2_device v4l2_dev;
	struct video_device *vfd;
	struct v4l2_m2m_dev *m2m;
	struct mutex mutex;
	unsigned int users;		/* streaming contexts, under mutex */
	spinlock_t lock;		/* curr */
	struct jpu_ctx *curr;
	struct delayed_work timeout;
	u32 huff[JPU_HUFF_WORDS];
};

struct jpu_ctx {
	struct v4l2_fh fh;
	struct jpu_dev *jpu;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *quality;
	const struct jpu_fmt *fmt;
	u32 width, height;		/* coded: whole 16x16 blocks */
	u32 bpl;			/* luma; chroma follows it */
	struct v4l2_rect crop;		/* the picture in it, at 0,0 */
	u32 sizeimage;			/* of the JPEG */
	enum v4l2_colorspace colorspace;
	enum v4l2_ycbcr_encoding ycbcr_enc;
	enum v4l2_quantization quantization;
	enum v4l2_xfer_func xfer_func;
	bool powered;
};

struct jpu_buf {
	struct v4l2_m2m_buffer m2m;	/* first */
	u16 width, height;		/* what its headers will say */
	u8 quality;
};

static inline struct jpu_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct jpu_ctx, fh);
}

static struct jpu_buf *to_jpu_buf(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct jpu_buf, m2m.vb);
}

/* ---- tables and headers ---- */

/* libjpeg's quality scale: 50 is the standard's tables, 100 all ones. */
static u8 jpu_q(const u8 *table, unsigned int i, u32 quality)
{
	u32 scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;

	return clamp_t(u32, (table[i] * scale + 50) / 100, 1, 255);
}

/* The block's code table for a DHT table: (length - 1) << 16 | code, by symbol. */
static void jpu_huff(u32 *out, const u8 *dht)
{
	const u8 *symbol = dht + 16;
	u32 code = 0;
	unsigned int len, n;

	for (len = 1; len <= 16; len++, code <<= 1)
		for (n = dht[len - 1]; n; n--)
			out[*symbol++] = (len - 1) << 16 | code++;
}

static u8 *jpu_seg(u8 *p, u8 marker, u16 len)
{
	*p++ = 0xff;
	*p++ = marker;
	*p++ = (len + 2) >> 8;
	*p++ = (len + 2) & 0xff;
	return p;
}

static u8 *jpu_dht(u8 *p, u8 id, const u8 *table, u16 len)
{
	p = jpu_seg(p, 0xc4, len + 1);
	*p++ = id;
	memcpy(p, table, len);
	return p + len;
}

static void jpu_header(u8 *start, u32 width, u32 height, u32 quality)
{
	static const u8 jfif[] = { 'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0 };
	u8 *p = start;
	unsigned int t, i, fill;

	*p++ = 0xff;
	*p++ = 0xd8;
	p = jpu_seg(p, 0xe0, sizeof(jfif));
	memcpy(p, jfif, sizeof(jfif));
	p += sizeof(jfif);
	for (t = 0; t < 2; t++) {
		p = jpu_seg(p, 0xdb, 65);
		*p++ = t;
		for (i = 0; i < 64; i++)
			*p++ = jpu_q(t ? jpeg_chroma_q : jpeg_luma_q, i, quality);
	}
	p = jpu_seg(p, 0xc0, 15);
	*p++ = 8;
	*p++ = height >> 8;
	*p++ = height & 0xff;
	*p++ = width >> 8;
	*p++ = width & 0xff;
	*p++ = 3;
	for (t = 0; t < 3; t++) {
		*p++ = t + 1;
		*p++ = t ? 0x11 : 0x22;
		*p++ = t ? 1 : 0;
	}
	p = jpu_dht(p, 0x00, jpeg_luma_dc, sizeof(jpeg_luma_dc));
	p = jpu_dht(p, 0x10, jpeg_luma_ac, sizeof(jpeg_luma_ac));
	p = jpu_dht(p, 0x01, jpeg_chroma_dc, sizeof(jpeg_chroma_dc));
	p = jpu_dht(p, 0x11, jpeg_chroma_ac, sizeof(jpeg_chroma_ac));
	/* A comment up to where the scan starts. */
	fill = JPU_HEADER - (p - start) - 4;
	p = jpu_seg(p, 0xfe, fill);
	memset(p, 0, fill);
}

/* ---- the hardware ---- */

static void jpu_write(struct jpu_dev *jpu, u32 reg, u32 val) { writel(val, jpu->regs + reg); }
static u32 jpu_read(struct jpu_dev *jpu, u32 reg) { return readl(jpu->regs + reg); }

static void jpu_modify(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
}

static int jpu_reset(struct jpu_dev *jpu)
{
	u32 v;
	int ret;

	jpu_write(jpu, JPU_START, JPU_START_RESET);
	ret = readl_poll_timeout(jpu->regs + JPU_START, v, !(v & JPU_START_RESET), 5, 10000);
	if (ret)
		dev_err(jpu->dev, "reset did not finish: %#x\n", v);
	return ret;
}

/* The vendor's ar_video_jpeg_power_off and _on. */
static void jpu_power_off(struct jpu_dev *jpu)
{
	jpu_modify(jpu->iso + ISO_A, ISO_A_JPEG, 0);
	jpu_modify(jpu->iso + ISO_B, ISO_B_JPEG, 0);
	jpu_modify(jpu->clock, CLK_JPEG_GATE, 0);
	jpu_modify(jpu->crg + CRG_JPEG, 0, CRG_JPEG_RESET);
}

static int jpu_power_on(struct jpu_dev *jpu)
{
	int ret;

	jpu_modify(jpu->iso + ISO_A, ISO_A_JPEG, 0);
	jpu_modify(jpu->iso + ISO_B, ISO_B_JPEG, 0);
	jpu_modify(jpu->clock, CLK_JPEG_GATE, 0);
	jpu_modify(jpu->clock, CLK_JPEG_MASK, CLK_JPEG_300M);
	jpu_modify(jpu->crg + CRG_JPEG, CRG_JPEG_RESET, 0);
	udelay(10);
	jpu_modify(jpu->clock, 0, CLK_JPEG_GATE);
	udelay(10);
	jpu_modify(jpu->iso + ISO_A, 0, ISO_A_JPEG);
	jpu_modify(jpu->iso + ISO_B, 0, ISO_B_JPEG);
	usleep_range(100, 200);
	ret = jpu_reset(jpu);
	if (ret)
		jpu_power_off(jpu);
	return ret;
}

/* Limited-range samples (16-235) come out full range, as JPEG's are: the block
 * divides by less than the headers say, so what reads the picture stretches it
 * about mid-grey. Exact for the chroma; the luma ends up 2.4 of 255 dark. */
static u32 jpu_qmat(u32 q, bool chroma, bool limited)
{
	const u32 one = 0x80000;

	if (!limited)
		return q << 20 | one / q;
	return q << 20 | min(one - 1, one / q * 255 / (chroma ? 224 : 219));
}

static bool jpu_limited(const struct jpu_ctx *ctx)
{
	return ctx->quantization != V4L2_QUANTIZATION_FULL_RANGE && ctx->colorspace != V4L2_COLORSPACE_JPEG;
}

static void jpu_start(struct jpu_dev *jpu, struct jpu_ctx *ctx, const dma_addr_t *src,
		      dma_addr_t dst, u32 quality)
{
	const u32 begin = dst + JPU_HEADER;
	unsigned int t, i;

	jpu_write(jpu, JPU_CLP_INFO, 0);
	jpu_write(jpu, JPU_BBC_BASE, begin);
	jpu_write(jpu, JPU_BBC_END, dst + ctx->sizeimage);
	jpu_write(jpu, JPU_BBC_WR_PTR, begin);
	jpu_write(jpu, JPU_BBC_RD_PTR, begin);
	jpu_write(jpu, JPU_BBC_CUR_POS, 0);
	jpu_write(jpu, JPU_BBC_DATA_CNT, 64);
	jpu_write(jpu, JPU_BBC_EXT_ADDR, begin);
	jpu_write(jpu, JPU_BBC_INT_ADDR, 0);
	jpu_write(jpu, JPU_GBU_BT_PTR, 0);
	jpu_write(jpu, JPU_GBU_WD_PTR, 0);
	jpu_write(jpu, JPU_GBU_BBSR, 0);
	/* The end address alone does not stop it: it writes on past the buffer. At
	 * this limit it stops, without an interrupt, and the timeout resets it. */
	jpu_write(jpu, JPU_BBC_STRM_CTRL, JPU_STRM_LIMIT | (ctx->sizeimage - JPU_HEADER) / 256);
	jpu_write(jpu, JPU_GBU_CTRL, 0);
	jpu_write(jpu, JPU_GBU_BBER, 127);
	jpu_write(jpu, JPU_GBU_BBIR, 64);
	jpu_write(jpu, JPU_GBU_BBHR, 64);
	jpu_write(jpu, JPU_PIC_CTRL, JPU_PIC_CTRL_ENCODE);
	jpu_write(jpu, JPU_SCL_INFO, 0);
	jpu_write(jpu, JPU_DPB_CONFIG, ctx->fmt->planes == 2 ? JPU_DPB_INTERLEAVED : 0);
	jpu_write(jpu, JPU_RST_INTVAL, 0);
	jpu_write(jpu, JPU_BBC_CTRL, 1);
	jpu_write(jpu, JPU_OP_INFO, JPU_OP_420);

	jpu_write(jpu, JPU_HUFF_CTRL, 3);
	for (i = 0; i < JPU_HUFF_WORDS; i++)
		jpu_write(jpu, JPU_HUFF_DATA, jpu->huff[i]);
	jpu_write(jpu, JPU_HUFF_CTRL, 0);
	for (t = 0; t < 3; t++) {
		jpu_write(jpu, JPU_QMAT_CTRL, t << 6 | 3);
		for (i = 0; i < 64; i++) {
			u32 q = jpu_q(t ? jpeg_chroma_q : jpeg_luma_q, i, quality);

			jpu_write(jpu, JPU_QMAT_DATA, jpu_qmat(q, t, jpu_limited(ctx)));
		}
		jpu_write(jpu, JPU_QMAT_CTRL, t << 6);
	}

	jpu_write(jpu, JPU_PIC_SIZE, ctx->width << 16 | ctx->height);
	jpu_write(jpu, JPU_ROT_INFO, 0);
	jpu_write(jpu, JPU_MCU_INFO, JPU_MCU_420);
	jpu_write(jpu, JPU_BASE_Y, src[0]);
	jpu_write(jpu, JPU_BASE_CB, src[1]);
	jpu_write(jpu, JPU_BASE_CR, src[2]);
	jpu_write(jpu, JPU_STRIDE_Y, ctx->bpl);
	jpu_write(jpu, JPU_STRIDE_C, ctx->fmt->planes == 2 ? ctx->bpl : ctx->bpl / 2);
	jpu_write(jpu, JPU_STATUS, jpu_read(jpu, JPU_STATUS));
	jpu_write(jpu, JPU_START, JPU_START_PIC);
}

static void jpu_finish(struct jpu_dev *jpu, struct jpu_ctx *ctx, u32 scan)
{
	struct vb2_v4l2_buffer *src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	enum vb2_buffer_state state = scan ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR;

	vb2_set_plane_payload(&dst->vb2_buf, 0, scan ? JPU_HEADER + scan : 0);
	v4l2_m2m_buf_copy_metadata(src, dst, true);
	dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_job_finish(jpu->m2m, ctx->fh.m2m_ctx);
}

static void jpu_device_run(void *priv)
{
	struct jpu_ctx *ctx = priv;
	struct jpu_dev *jpu = ctx->jpu;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct jpu_buf *buf = to_jpu_buf(dst);
	const u32 luma = ctx->bpl * ctx->height;
	dma_addr_t a[3] = {};
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < ctx->fmt->mem_planes; i++)
		a[i] = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, i);
	if (ctx->fmt->mem_planes == 1) {
		a[1] = a[0] + luma;
		a[2] = a[1] + luma / 4;
	}
	if (ctx->fmt->planes == 2)
		a[2] = a[1];
	buf->quality = ctx->quality->cur.val;
	buf->width = ctx->crop.width;
	buf->height = ctx->crop.height;

	spin_lock_irqsave(&jpu->lock, flags);
	jpu->curr = ctx;
	schedule_delayed_work(&jpu->timeout, msecs_to_jiffies(JPU_TIMEOUT_MS));
	jpu_start(jpu, ctx, a, vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0), buf->quality);
	spin_unlock_irqrestore(&jpu->lock, flags);
}

static irqreturn_t jpu_irq(int irq, void *data)
{
	struct jpu_dev *jpu = data;
	struct jpu_ctx *ctx;
	u32 status, scan;

	spin_lock(&jpu->lock);
	ctx = jpu->curr;
	if (!ctx) {		/* maybe without a clock: its registers hang the bus */
		spin_unlock(&jpu->lock);
		return IRQ_NONE;
	}
	status = jpu_read(jpu, JPU_STATUS);
	if (!status) {
		spin_unlock(&jpu->lock);
		return IRQ_NONE;
	}
	jpu_write(jpu, JPU_STATUS, status);
	if (status != JPU_DONE) {
		/* No room left, or an error: the block must be reset, which may wait. */
		dev_dbg(jpu->dev, "status %#x, error block %#x\n", status, jpu_read(jpu, JPU_ERRMB));
		mod_delayed_work(system_wq, &jpu->timeout, 0);
		spin_unlock(&jpu->lock);
		return IRQ_HANDLED;
	}
	jpu->curr = NULL;
	scan = jpu_read(jpu, JPU_BBC_WR_PTR) - jpu_read(jpu, JPU_BBC_BASE);
	jpu_write(jpu, JPU_BBC_FLUSH, 0);
	spin_unlock(&jpu->lock);
	cancel_delayed_work(&jpu->timeout);
	if (scan > ctx->sizeimage - JPU_HEADER)
		scan = 0;
	jpu_finish(jpu, ctx, scan);
	return IRQ_HANDLED;
}

/* A picture that did not fit, or never finished: reset before its buffers go back. */
static void jpu_timeout(struct work_struct *work)
{
	struct jpu_dev *jpu = container_of(work, struct jpu_dev, timeout.work);
	struct jpu_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&jpu->lock, flags);
	ctx = jpu->curr;
	jpu->curr = NULL;
	spin_unlock_irqrestore(&jpu->lock, flags);
	if (!ctx)
		return;
	dev_warn_ratelimited(jpu->dev, "a picture failed, at %u of %u bytes\n",
			     jpu_read(jpu, JPU_BBC_WR_PTR) - jpu_read(jpu, JPU_BBC_BASE), ctx->sizeimage);
	jpu_reset(jpu);
	jpu_finish(jpu, ctx, 0);
}

static const struct v4l2_m2m_ops jpu_m2m_ops = {
	.device_run = jpu_device_run,
};

/* ---- formats ---- */

static void jpu_plane_sizes(const struct jpu_fmt *fmt, u32 bpl, u32 height, u32 *sizes)
{
	const u32 luma = bpl * height;

	if (fmt->mem_planes == 1) {
		sizes[0] = luma * 3 / 2;
		return;
	}
	sizes[0] = luma;
	sizes[1] = sizes[2] = luma / (fmt->planes == 2 ? 2 : 4);
}

static void jpu_colors(struct jpu_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	pix->colorspace = ctx->colorspace;
	pix->ycbcr_enc = ctx->ycbcr_enc;
	pix->quantization = ctx->quantization;
	pix->xfer_func = ctx->xfer_func;
}

static int jpu_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, JPU_NAME, sizeof(cap->driver));
	strscpy(cap->card, JPU_NAME, sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" JPU_NAME, sizeof(cap->bus_info));
	return 0;
}

static int jpu_enum_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(jpu_formats))
		return -EINVAL;
	f->pixelformat = jpu_formats[f->index].fourcc;
	return 0;
}

static int jpu_enum_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_JPEG;
	return 0;
}

static int jpu_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fs)
{
	unsigned int i;

	if (fs->index)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(jpu_formats); i++)
		if (jpu_formats[i].fourcc == fs->pixel_format)
			break;
	if (i == ARRAY_SIZE(jpu_formats) && fs->pixel_format != V4L2_PIX_FMT_JPEG)
		return -EINVAL;
	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise = (struct v4l2_frmsize_stepwise){ JPU_MIN, JPU_MAX_W, 16, JPU_MIN, JPU_MAX_H, 16 };
	return 0;
}

static const struct jpu_fmt *jpu_try_raw(struct v4l2_pix_format_mplane *pix)
{
	const struct jpu_fmt *fmt = &jpu_formats[0];
	u32 sizes[3], bpl;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(jpu_formats); i++)
		if (jpu_formats[i].fourcc == pix->pixelformat)
			fmt = &jpu_formats[i];
	pix->pixelformat = fmt->fourcc;
	pix->width = ALIGN(clamp_t(u32, pix->width, JPU_MIN, JPU_MAX_W), 16);
	pix->height = ALIGN(clamp_t(u32, pix->height, JPU_MIN, JPU_MAX_H), 16);
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = fmt->mem_planes;
	if (!pix->colorspace)
		pix->colorspace = V4L2_COLORSPACE_REC709;
	bpl = ALIGN(clamp_t(u32, pix->plane_fmt[0].bytesperline, pix->width, 4096), 32);
	jpu_plane_sizes(fmt, bpl, pix->height, sizes);
	for (i = 0; i < fmt->mem_planes; i++) {
		pix->plane_fmt[i].bytesperline = i && fmt->planes == 3 ? bpl / 2 : bpl;
		pix->plane_fmt[i].sizeimage = sizes[i];
	}
	return fmt;
}

static void jpu_try_jpeg(struct jpu_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	pix->pixelformat = V4L2_PIX_FMT_JPEG;
	pix->width = ctx->crop.width;
	pix->height = ctx->crop.height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = 0;
	/* Asked for, or a byte a pixel: twice what quality 95 needs of a detailed
	 * picture. One that does not fit comes back as an error. */
	pix->plane_fmt[0].sizeimage = pix->plane_fmt[0].sizeimage ?
		ALIGN(clamp_t(u32, pix->plane_fmt[0].sizeimage, 4096, SZ_8M), 4096) :
		ALIGN(ctx->width * ctx->height + JPU_HEADER, 4096);
	jpu_colors(ctx, pix);
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
}

static int jpu_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct jpu_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	memset(pix, 0, sizeof(*pix));
	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->plane_fmt[0].sizeimage = ctx->sizeimage;
		jpu_try_jpeg(ctx, pix);
		return 0;
	}
	pix->pixelformat = ctx->fmt->fourcc;
	pix->width = ctx->width;
	pix->height = ctx->height;
	pix->plane_fmt[0].bytesperline = ctx->bpl;
	jpu_colors(ctx, pix);
	jpu_try_raw(pix);
	return 0;
}

static int jpu_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		jpu_try_raw(&f->fmt.pix_mp);
	else
		jpu_try_jpeg(file_to_ctx(file), &f->fmt.pix_mp);
	return 0;
}

static int jpu_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct jpu_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct vb2_queue *cq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	const u32 w = pix->width, h = pix->height;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		jpu_try_jpeg(ctx, pix);
		ctx->sizeimage = pix->plane_fmt[0].sizeimage;
		return 0;
	}
	ctx->fmt = jpu_try_raw(pix);
	ctx->width = pix->width;
	ctx->height = pix->height;
	ctx->bpl = pix->plane_fmt[0].bytesperline;
	/* The size asked for is the picture's: 1080 lines of the 1088 coded ones. */
	ctx->crop = (struct v4l2_rect){ 0, 0, clamp(w, 16U, ctx->width), clamp(h, 16U, ctx->height) };
	ctx->colorspace = pix->colorspace;
	ctx->ycbcr_enc = pix->ycbcr_enc;
	ctx->quantization = pix->quantization;
	ctx->xfer_func = pix->xfer_func;
	if (!vb2_is_busy(cq))
		ctx->sizeimage = ALIGN(ctx->width * ctx->height + JPU_HEADER, 4096);
	return 0;
}

static int jpu_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct jpu_ctx *ctx = file_to_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(s->type))
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){ 0, 0, ctx->width, ctx->height };
		return 0;
	}
	return -EINVAL;
}

/* Only what the last row and column of blocks may hide. */
static int jpu_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct jpu_ctx *ctx = file_to_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(s->type) || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (vb2_is_streaming(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, s->type)))
		return -EBUSY;
	s->r.left = 0;
	s->r.top = 0;
	s->r.width = clamp(s->r.width, ctx->width - 15, ctx->width);
	s->r.height = clamp(s->r.height, ctx->height - 15, ctx->height);
	ctx->crop = s->r;
	return 0;
}

static const struct v4l2_ioctl_ops jpu_ioctl_ops = {
	.vidioc_querycap = jpu_querycap,
	.vidioc_enum_fmt_vid_cap = jpu_enum_cap,
	.vidioc_enum_fmt_vid_out = jpu_enum_out,
	.vidioc_enum_framesizes = jpu_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = jpu_g_fmt,
	.vidioc_g_fmt_vid_out_mplane = jpu_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = jpu_try_fmt,
	.vidioc_try_fmt_vid_out_mplane = jpu_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = jpu_s_fmt,
	.vidioc_s_fmt_vid_out_mplane = jpu_s_fmt,
	.vidioc_g_selection = jpu_g_selection,
	.vidioc_s_selection = jpu_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- queues ---- */

static unsigned int jpu_sizes(struct jpu_ctx *ctx, u32 type, u32 *sizes)
{
	if (!V4L2_TYPE_IS_OUTPUT(type)) {
		sizes[0] = ctx->sizeimage;
		return 1;
	}
	jpu_plane_sizes(ctx->fmt, ctx->bpl, ctx->height, sizes);
	return ctx->fmt->mem_planes;
}

static int jpu_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	u32 need[3];
	unsigned int i, n = jpu_sizes(vb2_get_drv_priv(vq), vq->type, need);

	if (*nplanes) {
		if (*nplanes != n)
			return -EINVAL;
		for (i = 0; i < n; i++)
			if (sizes[i] < need[i])
				return -EINVAL;
		return 0;
	}
	*nplanes = n;
	for (i = 0; i < n; i++)
		sizes[i] = need[i];
	return 0;
}

static int jpu_buf_prepare(struct vb2_buffer *vb)
{
	u32 need[3];
	unsigned int i, n = jpu_sizes(vb2_get_drv_priv(vb->vb2_queue), vb->vb2_queue->type, need);

	for (i = 0; i < n; i++)
		if (vb2_plane_size(vb, i) < need[i])
			return -EINVAL;
	return 0;
}

static void jpu_buf_queue(struct vb2_buffer *vb)
{
	struct jpu_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

/* The headers go in once the buffer is the CPU's again: a cached one's were
 * lost to the invalidation after the block wrote the scan otherwise. */
static void jpu_buf_finish(struct vb2_buffer *vb)
{
	struct jpu_buf *buf = to_jpu_buf(to_vb2_v4l2_buffer(vb));
	void *p;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) || vb->state != VB2_BUF_STATE_DONE ||
	    !vb2_get_plane_payload(vb, 0))
		return;
	p = vb2_plane_vaddr(vb, 0);
	if (p)
		jpu_header(p, buf->width, buf->height, buf->quality);
	else
		vb2_set_plane_payload(vb, 0, 0);
}

static int jpu_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct jpu_ctx *ctx = vb2_get_drv_priv(vq);
	struct jpu_dev *jpu = ctx->jpu;
	struct vb2_v4l2_buffer *vb;
	int ret = 0;

	if (ctx->powered)
		return 0;
	if (!jpu->users)
		ret = jpu_power_on(jpu);
	if (!ret) {
		jpu->users++;
		ctx->powered = true;
		return 0;
	}
	while ((vb = V4L2_TYPE_IS_OUTPUT(vq->type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)
						   : v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_QUEUED);
	return ret;
}

/* The running picture is done by now: v4l2_m2m_streamoff waited for it. */
static void jpu_stop_streaming(struct vb2_queue *vq)
{
	struct jpu_ctx *ctx = vb2_get_drv_priv(vq);
	struct jpu_dev *jpu = ctx->jpu;
	struct vb2_v4l2_buffer *vb;

	while ((vb = V4L2_TYPE_IS_OUTPUT(vq->type) ? v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)
						   : v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	if (!ctx->powered ||
	    vb2_is_streaming(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_TYPE_IS_OUTPUT(vq->type) ?
			     V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)))
		return;
	ctx->powered = false;
	if (!--jpu->users)
		jpu_power_off(jpu);
}

static const struct vb2_ops jpu_qops = {
	.queue_setup = jpu_queue_setup,
	.buf_prepare = jpu_buf_prepare,
	.buf_finish = jpu_buf_finish,
	.buf_queue = jpu_buf_queue,
	.start_streaming = jpu_start_streaming,
	.stop_streaming = jpu_stop_streaming,
};

static int jpu_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct vb2_queue *vq[] = { src_vq, dst_vq };
	struct jpu_ctx *ctx = priv;
	unsigned int i;
	int ret = 0;

	for (i = 0; i < 2 && !ret; i++) {
		vq[i]->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE : V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		vq[i]->io_modes = VB2_MMAP | VB2_DMABUF;
		vq[i]->drv_priv = ctx;
		vq[i]->ops = &jpu_qops;
		vq[i]->mem_ops = &vb2_dma_contig_memops;
		vq[i]->buf_struct_size = sizeof(struct jpu_buf);
		vq[i]->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		vq[i]->allow_cache_hints = 1;	/* cached memory for whoever reads the JPEG */
		vq[i]->lock = &ctx->jpu->mutex;
		vq[i]->dev = ctx->jpu->dev;
		ret = vb2_queue_init(vq[i]);
	}
	return ret;
}

/* ---- files ---- */

static int jpu_open(struct file *file)
{
	struct jpu_dev *jpu = video_drvdata(file);
	struct jpu_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->jpu = jpu;
	ctx->fmt = &jpu_formats[0];
	ctx->width = ctx->bpl = 1920;
	ctx->height = 1088;
	ctx->crop = (struct v4l2_rect){ 0, 0, 1920, 1080 };
	ctx->sizeimage = ALIGN(1920 * 1088 + JPU_HEADER, 4096);
	ctx->colorspace = V4L2_COLORSPACE_REC709;

	v4l2_ctrl_handler_init(&ctx->ctrls, 1);
	ctx->quality = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_JPEG_COMPRESSION_QUALITY,
					 1, 100, 1, 85);
	if (ctx->ctrls.error) {
		ret = ctx->ctrls.error;
		goto free_ctrls;
	}
	if (mutex_lock_interruptible(&jpu->mutex)) {
		ret = -ERESTARTSYS;
		goto free_ctrls;
	}
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(jpu->m2m, ctx, jpu_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&jpu->mutex);
		goto free_ctrls;
	}
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	v4l2_fh_add(&ctx->fh, file);
	ctx->fh.ctrl_handler = &ctx->ctrls;
	mutex_unlock(&jpu->mutex);
	return 0;

free_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return ret;
}

static int jpu_release(struct file *file)
{
	struct jpu_ctx *ctx = file_to_ctx(file);
	struct jpu_dev *jpu = ctx->jpu;

	mutex_lock(&jpu->mutex);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	mutex_unlock(&jpu->mutex);
	return 0;
}

static const struct v4l2_file_operations jpu_fops = {
	.owner = THIS_MODULE,
	.open = jpu_open,
	.release = jpu_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static const struct video_device jpu_videodev = {
	.name = JPU_NAME,
	.vfl_dir = VFL_DIR_M2M,
	.fops = &jpu_fops,
	.ioctl_ops = &jpu_ioctl_ops,
	.minor = -1,
	.release = video_device_release,
	.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING,
};

/* ---- the device ---- */

static void __iomem *jpu_map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	void __iomem *p = res ? devm_ioremap(&pdev->dev, res->start, resource_size(res)) : NULL;

	return p ?: IOMEM_ERR_PTR(-EINVAL);
}

static void jpu_release_memory(void *dev)
{
	of_reserved_mem_device_release(dev);
}

static int jpu_probe(struct platform_device *pdev)
{
	struct jpu_dev *jpu;
	struct video_device *vfd;
	int ret;

	jpu = devm_kzalloc(&pdev->dev, sizeof(*jpu), GFP_KERNEL);
	if (!jpu)
		return -ENOMEM;
	jpu->dev = &pdev->dev;
	mutex_init(&jpu->mutex);
	spin_lock_init(&jpu->lock);
	INIT_DELAYED_WORK(&jpu->timeout, jpu_timeout);
	jpu_huff(jpu->huff, jpeg_luma_ac);
	jpu_huff(jpu->huff + 256, jpeg_chroma_ac);
	jpu_huff(jpu->huff + 512, jpeg_luma_dc);
	jpu_huff(jpu->huff + 528, jpeg_chroma_dc);

	jpu->regs = devm_platform_ioremap_resource_byname(pdev, "jpeg");
	if (IS_ERR(jpu->regs))
		return PTR_ERR(jpu->regs);
	jpu->crg = jpu_map_shared(pdev, "media-crg");
	if (IS_ERR(jpu->crg))
		return PTR_ERR(jpu->crg);
	jpu->iso = jpu_map_shared(pdev, "isolation");
	if (IS_ERR(jpu->iso))
		return PTR_ERR(jpu->iso);
	jpu->clock = jpu_map_shared(pdev, "clock");
	if (IS_ERR(jpu->clock))
		return PTR_ERR(jpu->clock);
	jpu->irq = platform_get_irq(pdev, 0);
	if (jpu->irq < 0)
		return jpu->irq;
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/* memory-region, where the device tree has one: the codec's pool. */
	ret = of_reserved_mem_device_init(&pdev->dev);
	if (ret && ret != -ENODEV)
		return ret;
	if (!ret) {
		ret = devm_add_action_or_reset(&pdev->dev, jpu_release_memory, &pdev->dev);
		if (ret)
			return ret;
	}
	vb2_dma_contig_set_max_seg_size(&pdev->dev, DMA_BIT_MASK(32));
	ret = devm_request_irq(&pdev->dev, jpu->irq, jpu_irq, 0, JPU_NAME, jpu);
	if (ret)
		return ret;

	ret = v4l2_device_register(&pdev->dev, &jpu->v4l2_dev);
	if (ret)
		return ret;
	vfd = video_device_alloc();
	if (!vfd) {
		ret = -ENOMEM;
		goto unreg_v4l2;
	}
	*vfd = jpu_videodev;
	vfd->lock = &jpu->mutex;
	vfd->v4l2_dev = &jpu->v4l2_dev;
	video_set_drvdata(vfd, jpu);
	jpu->vfd = vfd;
	platform_set_drvdata(pdev, jpu);

	jpu->m2m = v4l2_m2m_init(&jpu_m2m_ops);
	if (IS_ERR(jpu->m2m)) {
		ret = PTR_ERR(jpu->m2m);
		goto rel_vdev;
	}
	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto rel_m2m;
	dev_info(&pdev->dev, "registered as /dev/%s\n", video_device_node_name(vfd));
	return 0;

rel_m2m:
	v4l2_m2m_release(jpu->m2m);
rel_vdev:
	video_device_release(vfd);
unreg_v4l2:
	v4l2_device_unregister(&jpu->v4l2_dev);
	return ret;
}

static void jpu_remove(struct platform_device *pdev)
{
	struct jpu_dev *jpu = platform_get_drvdata(pdev);

	video_unregister_device(jpu->vfd);
	cancel_delayed_work_sync(&jpu->timeout);
	v4l2_m2m_release(jpu->m2m);
	v4l2_device_unregister(&jpu->v4l2_dev);
}

static const struct of_device_id jpu_match[] = {
	{ .compatible = "artosyn,ar9311-jpeg" },
	{ }
};
MODULE_DEVICE_TABLE(of, jpu_match);

static struct platform_driver jpu_driver = {
	.probe = jpu_probe,
	.remove = jpu_remove,
	.driver = {
		.name = JPU_NAME,
		.of_match_table = jpu_match,
	},
};
module_platform_driver(jpu_driver);

MODULE_DESCRIPTION("AR9311 JPEG encoder (V4L2 memory-to-memory)");
MODULE_ALIAS("platform:" JPU_NAME);
MODULE_LICENSE("GPL");
