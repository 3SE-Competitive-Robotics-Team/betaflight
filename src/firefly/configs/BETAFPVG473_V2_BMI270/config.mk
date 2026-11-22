# Matrix 5IN1 II with its onboard CRSF receiver, analog VTX and flash.
TARGET_SRC += io/firefly_serial_protocol.c
EXTRA_FLAGS += -DCLOUD_BUILD -DUSE_DSHOT -DUSE_SERIALRX -DUSE_SERIALRX_CRSF \
               -DUSE_TELEMETRY -DUSE_TELEMETRY_CRSF -DUSE_OSD_SD -DUSE_VTX -DUSE_BLACKBOX
