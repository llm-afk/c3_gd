FLASHDB := third_party/flashdb
FAL := $(FLASHDB)/fal
CPPFLAGS += -Iapp -I$(FLASHDB)/inc -I$(FAL)/inc
OBJECTS += $(addprefix $(BUILD)/,$(addsuffix .o,fdb fdb_kvdb fdb_tsdb fdb_utils fal fal_flash fal_partition))
vpath %.c $(FLASHDB)/src $(FAL)/src $(PERIPH)/src
