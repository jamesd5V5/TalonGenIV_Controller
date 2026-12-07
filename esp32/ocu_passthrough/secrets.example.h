// Copy this file to secrets.h (same folder) and fill it in. secrets.h is in .gitignore.
//
// Bluetooth addresses allowed to connect to the bridge, lower case "aa:bb:cc:dd:ee:ff",
// each in quotes and followed by a comma. Leave it empty to let anyone connect (testing only).
// Find the laptop's address in the "#BT CONNECTED ..." line the ESP32 prints over USB.
#pragma once

#define BT_ALLOWED_PEERS \
  /* "aa:bb:cc:dd:ee:ff", */
