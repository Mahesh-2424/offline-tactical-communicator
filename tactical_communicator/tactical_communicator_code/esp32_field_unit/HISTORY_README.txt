MESSAGE HISTORY (LittleFS) - field unit
1. Arduino IDE: Tools > Partition Scheme > choose one with a big storage area, e.g. "16M Flash (3MB APP/9.9MB FATFS)". Tools > Flash Size = 16MB. (Upload once after changing.)
2. Upload esp32_field_unit.ino as usual. No extra library to install (LittleFS comes with the ESP32 core).
3. (v15) The code mounts the partition by trying the label "ffat" first (used by the FATFS schemes) and then the default label "spiffs", so either scheme works. First start formats the storage area (takes a few seconds). After that: send/receive messages, wait 2 s, switch off, switch on - the list returns.
4. Erase history: hold the SOS button while switching on, keep holding 2 s until "History erased".
Notes: last 9 messages kept. A message still "sending" at power-off shows as failed after restart. Saved text is not encrypted.
