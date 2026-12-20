#pragma once
#include "Arduino.h"
#include <vector>
#define BLE_HS_ADV_F_DISC_GEN 2
#define BLE_HS_ADV_F_BREDR_UNSUP 4
#define BLE_HS_IO_NO_INPUT_OUTPUT 3
namespace NIMBLE_PROPERTY { enum { READ = 1, WRITE = 2, WRITE_NR = 4, NOTIFY = 8, INDICATE = 16 }; }
struct NimBLEConnInfo {};
struct NimBLEAttValue { std::vector<uint8_t> v; const uint8_t *data() const { return v.data(); } size_t size() const { return v.size(); } };
struct NimBLEUUID { NimBLEUUID(const char *) {} NimBLEUUID(uint16_t) {} };
struct NimBLEAddress { std::string toString() const { return "a1:b2:c3:d4:e5:f6"; } };
// client side, for the standalone (-DSOLO) build's own OBD adapter link: nothing is ever found in the preview
struct NimBLEAdvertisedDevice { std::string getName() const { return ""; } NimBLEAddress getAddress() const { return {}; } bool isAdvertisingService(NimBLEUUID) const { return false; } };
struct NimBLEScanResults { int getCount() const { return 0; } const NimBLEAdvertisedDevice *getDevice(int) const { return nullptr; } };
struct NimBLEScan { void setActiveScan(bool) {} NimBLEScanResults getResults(uint32_t, bool) { return {}; } };
class NimBLERemoteCharacteristic { public: bool canNotify() { return false; } bool canIndicate() { return false; } bool canWrite() { return false; } bool canWriteNoResponse() { return false; }
  template <class F> bool subscribe(bool, F) { return false; } bool writeValue(const uint8_t *, size_t, bool) { return false; } };
class NimBLERemoteService { public: std::vector<NimBLERemoteCharacteristic *> getCharacteristics(bool) { return {}; } };
class NimBLEClient { public: bool connect(const NimBLEAdvertisedDevice *) { return false; } bool isConnected() { return false; } void disconnect() {}
  NimBLERemoteService *getService(NimBLEUUID) { return nullptr; } std::vector<NimBLERemoteService *> getServices(bool) { return {}; } };
class NimBLECharacteristic;
struct NimBLECharacteristicCallbacks {
  virtual ~NimBLECharacteristicCallbacks() {}
  virtual void onWrite(NimBLECharacteristic *, NimBLEConnInfo &) {}
  virtual void onSubscribe(NimBLECharacteristic *, NimBLEConnInfo &, uint16_t) {}
};
class NimBLECharacteristic {
 public:
  NimBLEAttValue val;
  NimBLEAttValue getValue() { return val; }
  void setValue(const uint8_t *b, size_t n) { val.v.assign(b, b + n); }
  void notify() {}
  void setCallbacks(NimBLECharacteristicCallbacks *) {}
};
class NimBLEServer;
struct NimBLEServerCallbacks { virtual ~NimBLEServerCallbacks() {} virtual void onConnect(NimBLEServer *, NimBLEConnInfo &) {} virtual void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) {} };
struct NimBLEService { NimBLECharacteristic *createCharacteristic(const char *, int) { return new NimBLECharacteristic(); } void start() {} };
class NimBLEServer { public: void setCallbacks(NimBLEServerCallbacks *) {} NimBLEService *createService(const char *) { return new NimBLEService(); } };
struct NimBLEAdvertisementData { void setFlags(int) {} void setName(const char *) {} void setCompleteServices(NimBLEUUID) {} };
struct NimBLEAdvertising { void setAdvertisementData(NimBLEAdvertisementData &) {} void setScanResponseData(NimBLEAdvertisementData &) {} void start() {} };
struct NimBLEDevice {
  static void init(const char *) {} static void setPower(int) {} static void setMTU(int) {}
  static void setSecurityAuth(bool, bool, bool) {} static void setSecurityIOCap(int) {}
  static NimBLEServer *createServer() { return new NimBLEServer(); }
  static NimBLEAdvertising *getAdvertising() { static NimBLEAdvertising a; return &a; }
  static void startAdvertising() {}
  static NimBLEAddress getAddress() { return NimBLEAddress(); }
  static NimBLEScan *getScan() { static NimBLEScan sc; return &sc; }
  static NimBLEClient *createClient() { return new NimBLEClient(); }
};
