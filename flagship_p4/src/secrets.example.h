// secrets.example.h -- copy to secrets.h (gitignored) and fill in
#pragma once
// The network a board without a saved list joins on first boot. Both stay ""
// in a release image: a new board then opens setup at once.
#define SECRET_WIFI_SSID     ""
#define SECRET_WIFI_PASSWORD ""
// The BENCH image's OTA key (flagship_p4_bench only; the release image
// compiles no key and takes a PAIR double press instead, ValenceOta.h).
// Compared constant-time against the X-OTA-Token header; a LAN host that has
// it can overwrite a bench board's firmware, so make it long and random
// (python -c "import secrets; print(secrets.token_hex(24))"). tools/ota.py
// reads it out of secrets.h.
#define SECRET_OTA_TOKEN     "replace-me-with-48-random-hex-characters"
