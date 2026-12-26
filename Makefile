# =====================================================================
#  Makefile - Surfers Train (PS2, ps2sdk + gsKit)
#  Requiere la variable de entorno PS2SDK (la trae la imagen ps2dev).
# =====================================================================

EE_BIN    = surfers_train.elf
EE_OBJS   = main.o

# gsKit + dmaKit para el render, libpad para el mando, libc/libm para el resto
EE_LIBS   = -lgskit -ldmakit -lpad -lkernel -lc -lm

EE_CFLAGS = -O2 -Wall -Wextra -DPS2 -Wno-unused-parameter

include $(PS2SDK)/samples/Makefile.pref
include $(PS2SDK)/samples/Makefile.eeglobal
