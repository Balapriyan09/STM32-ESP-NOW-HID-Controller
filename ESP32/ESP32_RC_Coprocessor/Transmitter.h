#pragma once

#include <atomic>
#include "Common.h"
#include "Protocol.h"

namespace EspNowRcLink {

class Transmitter {
public:
  enum State {
    DISCOVERING,
    TRANSMITTING,
  };

  Transmitter();
  ~Transmitter();
  int begin(bool enSoftAp = false);
  void end();                                   // radio teardown: no receive callback can run after this returns
  static void handleNativeRx(const uint8_t *mac, const uint8_t *data, int len);   // esp_now receive hook (native transport)
  int update();
  void setChannel(size_t c, unsigned int value);
  int getSensor(size_t sensorId) const;
  void commit();

  // Read-only diagnostics. Counting only: nothing here changes pairing or transmission behaviour.
  struct Stats {
    volatile uint32_t rxValid = 0;        // frames received with a valid length + checksum (any sender)
    volatile uint32_t pairReqHeard = 0;   // PAIR_REQ with a valid channel handled (-> peer added, PAIR_RES sent)
    volatile uint32_t pairResSent = 0;    // PAIR_RES frames handed to the radio
    volatile uint32_t rcSent = 0;         // RC_DATA frames handed to the radio
    volatile uint32_t fcAlive = 0;        // FC_ALIVE keep-alives received (the protocol defines 1 per second, if the receiver firmware sends them)
    volatile uint32_t fcData = 0;         // FC_DATA telemetry frames received
    volatile uint32_t sendFail = 0;       // WifiEspNow.send() returned false (RC_DATA or PAIR_RES)
    volatile uint32_t rxRingFull = 0;     // received frames dropped because the ring was full
    volatile uint32_t rxRaw = 0;          // EVERY frame the radio delivered to the callback, valid or not, any sender
    volatile uint32_t rxBadLen = 0;       // ... dropped: length outside the protocol sizes
    volatile uint32_t rxBadSum = 0;       // ... dropped: checksum mismatch
    volatile uint32_t addPeerFail = 0;    // esp_now_add_peer() failed after a PAIR_REQ
    volatile uint8_t lastRxType = 0;      // first byte / length of the most recent frame heard (what is the drone sending?)
    volatile uint8_t lastRxLen = 0;
  };
  const Stats &stats() const { return _stats; }
  State state() const { return _state; }
  size_t channel() const { return _channel; }
  const uint8_t *peer() const { return _peer; }
  static int lastEspError();                    // last non-OK esp_now_* result (0 = none), native transport only

private:
  void _handleDiscovery();
  void _handleTransmit();
  void _handleReceived();
  bool _allowed(const uint8_t *mac) const;

  static void _handleRx(const uint8_t* mac, const uint8_t *buf, size_t count, void *arg) IRAM_ATTR;
  static const uint8_t BCAST_PEER[WIFIESPNOW_ALEN];
  static Transmitter *_active;                  // the single live instance (native receive hook)

  MessageRc _channels;
  MessageFc _sensors;
  size_t _channel = WIFI_CHANNEL_MIN;
  uint8_t _peer[WIFIESPNOW_ALEN] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  uint32_t _next_discovery = 0;
  State _state = DISCOVERING;
  // Received messages: single-producer (Wi-Fi task callback) / single-consumer (loop task) ring, fixed storage.
  // The previous std::queue was pushed (heap allocation) from the Wi-Fi task while update() popped it from the loop
  // task: an unsynchronised data race that can corrupt the heap. When full, new messages are dropped (telemetry /
  // beacons are periodic, nothing is lost for good).
  static const uint8_t RX_RING = 8;
  Message _ring[RX_RING];
  std::atomic<uint8_t> _head{0};   // written by the callback only
  std::atomic<uint8_t> _tail{0};   // written by update() only
  bool _ready = false;
  Stats _stats;
};

}
