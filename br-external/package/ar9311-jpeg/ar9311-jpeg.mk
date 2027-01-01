################################################################################
#
# ar9311-jpeg
#
################################################################################

AR9311_JPEG_VERSION = 1
AR9311_JPEG_SITE = $(BR2_EXTERNAL_FPVOS_PATH)/package/ar9311-jpeg/src
AR9311_JPEG_SITE_METHOD = local
AR9311_JPEG_LICENSE = GPL-2.0-only
AR9311_JPEG_MODULE_SUBDIRS = .

$(eval $(kernel-module))
$(eval $(generic-package))
