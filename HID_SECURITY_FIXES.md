# BLE HID Security Fixes for Mac OS Compatibility

## Overview
This document describes the critical security fixes implemented to make the BLE HID mouse compatible with Mac OS and comply with the Bluetooth HID specification.

## Critical Issues Fixed

### 1. ⚠️ Missing Encryption Requirements on HID Characteristics (HIGHEST PRIORITY)

**Problem:**
All HID characteristics were accessible without encryption, violating the HID specification and preventing Mac OS pairing.

**Solution:**
- Added `security_mode` field to `sCharacteristic` structure in `urf_ble_att_process.h`
- Added security mode constants in `ble_const.h`:
  - `ATT_SECURITY_NONE` (0x00) - No security required
  - `ATT_SECURITY_ENCRYPTED` (0x01) - Link must be encrypted
  - `ATT_SECURITY_AUTHENTICATED` (0x02) - Link must be authenticated

- Set all HID characteristics to require encryption:
  ```c
  hid_info_chr.security_mode = ATT_SECURITY_ENCRYPTED;
  hid_report_map_chr.security_mode = ATT_SECURITY_ENCRYPTED;
  hid_control_point_chr.security_mode = ATT_SECURITY_ENCRYPTED;
  hid_protocol_mode_chr.security_mode = ATT_SECURITY_ENCRYPTED;
  hid_mouse_report_chr.security_mode = ATT_SECURITY_ENCRYPTED;
  ```

### 2. ⚠️ Missing ATT Error Response for Unauthorized Access

**Problem:**
No error was returned when attempting to read/write encrypted characteristics before pairing.

**Solution:**
- Added `ATT_ERROR_INSUFFICIENT_AUTHENTICATION` (0x05) constant
- Modified `ble_process_ATT()` to accept `sSMP_link` parameter
- Added security checks in ATT handlers for:
  - `ATT_READ_REQ` - Read requests
  - `ATT_WRITE_REQ` - Write requests with response
  - `ATT_WRITE_CMD` - Write requests without response

**Security Check Logic:**
```c
if(chr->security_mode != ATT_SECURITY_NONE) {
    if(smp_link && !smp_link->is_secure) {
        // Return ATT error 0x05 - Insufficient Authentication
        ble_ATT_error_respond(opcode, handle, 
                            ATT_ERROR_INSUFFICIENT_AUTHENTICATION, att_link);
        return;
    }
}
```

### 3. ⚠️ Incorrect Security Request Flags

**Problem:**
Security request only included `SMP_AUTHREQ_BONDING` (0x01), missing MITM protection.

**Solution:**
Changed to request both bonding and MITM:
```c
// FIXED: Request bonding with MITM protection (0x05)
ble_peripheral_request_security(SMP_AUTHREQ_BONDING | SMP_AUTHREQ_MITM);
```

### 4. ⚠️ HID Control Point Had Wrong Properties

**Problem:**
Control Point was defined as readable + writable, but HID spec requires write-only.

**Solution:**
```c
// FIXED: Write Without Response only (not readable)
hid_control_point_chr.properties = CHARACTERISTIC_WRITE_NO_RESP;
```

## Expected Pairing Flow with Mac OS

1. **Connection**: Mac connects to the device
2. **Service Discovery**: Mac discovers HID service (0x1812)
3. **Read Attempt**: Mac tries to read Report Map (0x2A4B)
4. **Security Error**: Device returns ATT Error 0x05 (Insufficient Authentication)
5. **Pairing Initiated**: Mac sends SMP Pairing Request
6. **Security Request**: Device confirms with SMP Pairing Response
7. **Pairing Complete**: Link is now encrypted (`smp_link->is_secure = 1`)
8. **Read Success**: Mac reads Report Map successfully
9. **Enable Notifications**: Mac writes to Client Characteristic Configuration (CCC)
10. **Mouse Active**: Device sends mouse reports via notifications

## File Modifications

### Core Library Files:
1. **urf_lib/ble_const.h**
   - Added `ATT_ERROR_INSUFFICIENT_AUTHENTICATION` (0x05)
   - Added `ATT_SECURITY_*` constants

2. **urf_lib/urf_ble_att_process.h**
   - Added `security_mode` field to `sCharacteristic` structure
   - Added `#include "urf_ble_smp_process.h"`
   - Modified `ble_process_ATT()` signature to include `sSMP_link*`

3. **urf_lib/urf_ble_att_process.c**
   - Updated `ble_process_ATT()` to accept `smp_link` parameter
   - Added security checks in `ATT_READ_REQ` handler
   - Added security checks in `ATT_WRITE_REQ` handler
   - Added security checks in `ATT_WRITE_CMD` handler

4. **urf_lib/urf_ble_peripheral.c**
   - Updated call to `ble_process_ATT()` to pass `&smp_link`

### Application File:
5. **main.c**
   - Added comprehensive security documentation in header comment
   - Set `security_mode = ATT_SECURITY_NONE` for GAP characteristics
   - Set `security_mode = ATT_SECURITY_ENCRYPTED` for all HID characteristics
   - Fixed HID Control Point properties (removed READ)
   - Fixed security request to include MITM flag

## Testing Checklist

- [ ] Device advertises as "UpDown Mouse"
- [ ] Mac can discover the device
- [ ] Mac connection succeeds
- [ ] Pairing dialog appears on Mac
- [ ] After pairing, HID mouse appears in Bluetooth preferences
- [ ] Mouse cursor moves up and down every 500ms
- [ ] Device reconnects automatically after disconnection
- [ ] Debug UART shows:
  - "BLE connected"
  - "Mouse notifications enabled"
  - No "encryption required" errors after pairing

## Debug Messages

When debugging, you should see these messages in the correct order:

```
Starting BLE HID mouse example
Advertising as UpDown Mouse
BLE connected
ATT READ blocked: encryption required    # First Report Map read attempt
Mouse notifications enabled               # After pairing completes
Status: connected, notifications on
```

## Why These Changes Are Critical

**For Mac OS:**
- Mac OS strictly enforces HID security requirements
- Without encryption on Report Map, Mac refuses to complete pairing
- ATT error 0x05 is the correct way to signal "pair first, then read"

**For HID Specification:**
- HID devices MUST protect sensitive characteristics
- Report Map contains the HID descriptor (how to interpret reports)
- Control Point must be write-only per HID spec

**For Security:**
- Prevents unauthorized devices from reading HID configuration
- Ensures only paired devices can send mouse/keyboard input
- Protects against eavesdropping of HID reports

## Backward Compatibility

These changes maintain backward compatibility with:
- Devices that already support encryption (no impact)
- Non-HID BLE services (GAP attributes remain unencrypted)
- Existing BLE peripheral functionality

The security checks are only applied to characteristics marked with `ATT_SECURITY_ENCRYPTED`, so other services/characteristics continue to work normally.

## References

- Bluetooth Core Specification v5.3, Vol 3, Part C (ATT Protocol)
- HID over GATT Profile Specification v1.0
- Apple Developer Documentation: HID Service Requirements
