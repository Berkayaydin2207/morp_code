C_SOURCES = supurge.c taban.c harita.c plan.c
CFLAGS += -O2 -D_USE_MATH_DEFINES

null :=
space := $(null) $(null)
WEBOTS_HOME_PATH ?= $(subst $(space),\ ,$(strip $(subst \,/,$(WEBOTS_HOME))))
include $(WEBOTS_HOME_PATH)/resources/Makefile.include
