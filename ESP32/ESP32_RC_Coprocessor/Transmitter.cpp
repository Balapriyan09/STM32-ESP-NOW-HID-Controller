#include "Transmitter.h"
#include <algorithm>
#if ESPNOW_USE_NATIVE && defined(ARDUINO_ARCH_ESP32)
#include <esp_now.h>
#endif

namespace EspNowRcLink {

const uint8_t Transmitter::BCAST_PEER[WIFIESPNOW_ALEN] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

Transmitter *Transmitter::_active = nullptr;
static volatile int s_lastEspErr = 0;
int Transmitter::lastEspError() { return s_lastEspErr; }

// ---- transport: the ESP-NOW driver directly (default), or the WifiEspNow library (ESPNOW_USE_NATIVE 0) ----
#if ESPNOW_USE_NATIVE
static bool tpAddPeer(const uint8_t* mac)
{
  if(esp_now_is_peer_exist(mac)) return true;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, mac, 6);
  p.channel = 0;                  // 0 = follow the current channel (we hop / follow the drone's channel ourselves)
  p.ifidx = WIFI_IF_AP;           // this transmitter runs the hidden soft-AP, exactly like the library path
  p.encrypt = false;
  const esp_err_t e = esp_now_add_peer(&p);
  if(e != ESP_OK) s_lastEspErr = (int)e;
  return e == ESP_OK;
}
static bool tpSend(const uint8_t* mac, const uint8_t* buf, size_t n)
{
  const esp_err_t e = esp_now_send(mac, buf, n);
  if(e != ESP_OK) s_lastEspErr = (int)e;
  return e == ESP_OK;
}
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void nativeRxCb(const esp_now_recv_info_t* info, const uint8_t* data, int len)
{
  if(info) Transmitter::handleNativeRx(info->src_addr, data, len);
}
#else
static void nativeRxCb(const uint8_t* mac, const uint8_t* data, int len)
{
  Transmitter::handleNativeRx(mac, data, len);
}
#endif
#else
static bool tpAddPeer(const uint8_t* mac) { return WifiEspNow.addPeer(mac); }
static bool tpSend(const uint8_t* mac, const uint8_t* buf, size_t n) { return WifiEspNow.send(mac, buf, n); }
#endif

template<typename M>
bool _send(const uint8_t* mac, M& m)
{
  m.csum = checksum(m);
  return tpSend(mac, (const uint8_t*)&m, sizeof(M));
}

void Transmitter::handleNativeRx(const uint8_t *mac, const uint8_t *data, int len)
{
  Transmitter *dev = _active;
  if(!dev || !mac || !data || len <= 0) return;
  _handleRx(mac, data, (size_t)len, dev);
}

void Transmitter::_handleRx(const uint8_t *mac, const uint8_t *buf, size_t count, void *arg)
{
  //debugMessage(mac, buf, count);

  auto dev = reinterpret_cast<Transmitter*>(arg);
  if(!dev) return;
  dev->_stats.rxRaw++;
  dev->_stats.lastRxType = count ? buf[0] : 0;
  dev->_stats.lastRxLen = (uint8_t)(count > 255 ? 255 : count);

  if(count < PAYLOAD_SIZE_MIN || count > PAYLOAD_SIZE_MAX) { dev->_stats.rxBadLen++; return; }
  if(checksum(buf, count - 1) != buf[count - 1]) { dev->_stats.rxBadSum++; return; }

  dev->_stats.rxValid++;
  if(dev->_state == TRANSMITTING && !dev->_allowed(mac)) return;

  Message m;
  std::copy_n(mac, WIFIESPNOW_ALEN, m.mac);
  m.len = std::min(count, PAYLOAD_SIZE_MAX);
  std::copy_n(buf, m.len, m.payload);
  const uint8_t h = dev->_head.load(std::memory_order_relaxed);
  const uint8_t nx = (uint8_t)((h + 1) % RX_RING);
  if(nx == dev->_tail.load(std::memory_order_acquire)) { dev->_stats.rxRingFull++; return; }   // full: drop
  dev->_ring[h] = m;
  dev->_head.store(nx, std::memory_order_release);
}

Transmitter::Transmitter(): _channel(WIFI_CHANNEL_DEFAULT) {}

Transmitter::~Transmitter() { if(_active == this) _active = nullptr; }

int Transmitter::begin(bool enSoftAp)
{
  if(enSoftAp)
  {
    if(!WiFi.softAP("ESPNOW-TX", nullptr, _channel, 1)) return 0;
  }

#if ESPNOW_USE_NATIVE
  if(esp_now_init() != ESP_OK) return 0;
  _active = this;
  if(esp_now_register_recv_cb(nativeRxCb) != ESP_OK) return 0;
#else
  if (!WifiEspNow.begin()) return 0;

  WifiEspNow.onReceive(_handleRx, this);
#endif

  return 1;
}

void Transmitter::end()
{
#if ESPNOW_USE_NATIVE
  esp_now_unregister_recv_cb();
  esp_now_deinit();
  if(_active == this) _active = nullptr;
#else
  WifiEspNow.end();
#endif
}

int Transmitter::update()
{
  switch(_state)
  {
    case DISCOVERING:
      // scan wifi channels
      _handleDiscovery();
      break;
    case TRANSMITTING:
      // send rc channels
      _handleTransmit();
  }

  // process response queue
  _handleReceived();

  return 0;
}

void Transmitter::_handleDiscovery()
{
  // increment channel every 200ms
  uint32_t now = millis();
  if(now >= _next_discovery)
  {
    _channel++;
    if(_channel > WIFI_CHANNEL_MAX) _channel = WIFI_CHANNEL_MIN;
    _wifi_set_channel(_channel);
    _next_discovery = now + LINK_DISCOVERY_INTERVAL_MS;
  }
}

void Transmitter::_handleTransmit()
{
  if(_ready)
  {
    if(_send(_peer, _channels)) _stats.rcSent++; else _stats.sendFail++;
    _ready = false;
  }
}

void Transmitter::_handleReceived()
{
  for (;;)
  {
    const uint8_t t = _tail.load(std::memory_order_relaxed);
    if(t == _head.load(std::memory_order_acquire)) break;
    const Message m = _ring[t];                 // copy out, then release the slot
    _tail.store((uint8_t)((t + 1) % RX_RING), std::memory_order_release);

    //debugMessage(m.mac, m.payload, m.len);

    switch(m.type)
    {
      case PAIR_REQ:
      {
        const auto pr = reinterpret_cast<const MessagePairRequest*>(m.payload);
        if(pr->channel >= WIFI_CHANNEL_MIN && pr->channel <= WIFI_CHANNEL_MAX)
        {
          _channel = pr->channel; // assign channel
          _wifi_set_channel(_channel);
          _state = TRANSMITTING; // stop discovery if active

          std::copy_n(m.mac, WIFIESPNOW_ALEN, _peer); // remember peer address
          if(!tpAddPeer(_peer)) _stats.addPeerFail++;
          MessagePairResponse m;

          _stats.pairReqHeard++;
          if(_send(_peer, m)) _stats.pairResSent++; else _stats.sendFail++; // notify receiver
        }
        break;
      }
      case FC_DATA:
        // receive telemetry data
        std::copy_n(m.payload, sizeof(MessageFc), (uint8_t*)&_sensors);
        _stats.fcData++;
        break;

      case FC_ALIVE:
        // TODO:
        _stats.fcAlive++;
        break;

      default:
        break;
    }
  }
}

void Transmitter::setChannel(size_t c, unsigned int value)
{
  value = constrain(value, PWM_INPUT_MIN, PWM_INPUT_MAX);
  if(c > RC_CHANNEL_MAX) return;
  switch(c)
  {
    case 0: _channels.ch1 = value; break;
    case 1: _channels.ch2 = value; break;
    case 2: _channels.ch3 = value; break;
    case 3: _channels.ch4 = value; break;
    case 4: _channels.ch5 = MessageRc::encodeAux(value); break;
    case 5: _channels.ch6 = MessageRc::encodeAux(value); break;
    case 6: _channels.ch7 = MessageRc::encodeAux(value); break;
    case 7: _channels.ch8 = MessageRc::encodeAux(value); break;
  }
}

bool Transmitter::_allowed(const uint8_t *mac) const
{
  return std::equal(_peer, _peer + WIFIESPNOW_ALEN, mac);
}

int Transmitter::getSensor(size_t id) const
{
  switch(id)
  {
    case 0: return _sensors.ch1;
    case 1: return _sensors.ch2;
    case 2: return _sensors.ch3;
    case 3: return _sensors.ch4;
  }
  return -1;
}

void Transmitter::commit()
{
  _ready = true;
}

}
