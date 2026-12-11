# urf_lib BLE options for the uMyo firmware. Included by Makefile and sim/Makefile so the
# host simulator always tests the configuration that gets flashed.
#
# Macros defined in urf_lib .c files can only be overridden here (CFLAGS), not from a uMyo header.
#   URF_BLE_LL_STRICT_ACK=1   spec-compliant connection-event handler (needed for iOS);
#                             0 = original urf_lib link layer, for A/B testing
#   URF_BLE_LL_MAX_OCTETS     LL payload advertised in LL_LENGTH_REQ/RSP (27..251)
#   URF_BLE_ATT_MAX_MTU       largest ATT MTU we accept in Exchange MTU
#   URF_BLE_MAX_VALUE_LEN     characteristic value buffer size (MTU - 3)
#   BLE_FORCE_SAME_EVENT_RESPONSE  0 = deferred LL answers (what Android/Samsung needs)
URF_BLE_FLAGS ?= -DURF_BLE_LL_STRICT_ACK=1 -DURF_BLE_LL_MAX_OCTETS=251 \
  -DURF_BLE_ATT_MAX_MTU=247 -DURF_BLE_MAX_VALUE_LEN=244 -DBLE_FORCE_SAME_EVENT_RESPONSE=0
