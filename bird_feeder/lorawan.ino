#include <MKRWAN.h>
#include "arduino_secrets.h"

// Credentials are stored in arduino_secrets.h.
const char *appEui = SECRET_APP_EUI;
const char *appKey = SECRET_APP_KEY;

LoRaModem modem;
bool lorawanModemReady = false;
bool lorawanConnected = false;

bool lorawanJoin() {
  if (!lorawanModemReady) {
    // Change this to your regional band (eg. US915, AS923, ...).
    if (!modem.begin(EU868)) {
      Serial.println("Failed to start LoRaWAN module");
      lorawanConnected = false;
      return false;
    }
    lorawanModemReady = true;

    Serial.print("Your device EUI is: ");
    Serial.println(modem.deviceEUI());
  }

  if (lorawanConnected) {
    return true;
  }

  if (!modem.joinOTAA(appEui, appKey)) {
    Serial.println("LoRaWAN OTAA join failed; will retry at the next scheduled uplink");
    return false;
  }

  lorawanConnected = true;
  return true;
}

void lorawanSetup() {
  lorawanJoin();
}

bool lorawanIsConnected() {
  return lorawanConnected;
}

bool lorawanSend(const byte *payload, size_t length) {
  // This is called only by the scheduled uplink handler, so failed joins
  // are retried at most once per uplink interval.
  if (!lorawanJoin()) {
    Serial.println("LoRaWAN unavailable; skipping this uplink");
    return false;
  }

  modem.beginPacket();
  modem.write(payload, length);
  int err = modem.endPacket(true);
  if (err > 0) {
    Serial.println("Message sent correctly!");
    return true;
  }

  lorawanConnected = false;
  Serial.println("Error sending message");
  Serial.println("Will attempt to rejoin at the next scheduled uplink");
  return false;
}