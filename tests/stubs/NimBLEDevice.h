#pragma once
// Behavioral doubles only: the real Arduino build validates upstream API compatibility.
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <cstdint>
#include <functional>
constexpr int ESP_PWR_LVL_P9=9;
namespace NIMBLE_PROPERTY { constexpr int READ=1, WRITE=2, NOTIFY=4, INDICATE=8; }
class NimBLEUUID {
  std::string value;
public:
  NimBLEUUID(uint16_t v): value(std::to_string(v)) {}
  NimBLEUUID(const char* v): value(v) {}
  std::string toString() const {return value;}
};
class NimBLEAddress {
  std::string value;
public:
  NimBLEAddress(const char* v=""): value(v) {}
  std::string toString() const {return value;}
};
class NimBLEConnInfo {
  uint16_t handle;
public:
  explicit NimBLEConnInfo(uint16_t h=1): handle(h) {}
  uint16_t getConnHandle() const { return handle; }
  NimBLEAddress getAddress() const { return NimBLEAddress("aa:bb"); }
  uint16_t getConnInterval() const { return 24; }
  uint16_t getConnLatency() const { return 0; }
  uint16_t getConnTimeout() const { return 400; }
};
class NimBLECharacteristic;
struct NimBLECharacteristicCallbacks {
  virtual ~NimBLECharacteristicCallbacks()=default;
  virtual void onWrite(NimBLECharacteristic*,NimBLEConnInfo&) {}
  virtual void onSubscribe(NimBLECharacteristic*,NimBLEConnInfo&,uint16_t) {}
  virtual void onStatus(NimBLECharacteristic*,NimBLEConnInfo&,int) {}
};
struct Delivery { std::vector<uint8_t> bytes; uint16_t handle; };
class NimBLECharacteristic {
  std::string value;
public:
  std::vector<Delivery> notifications, indications;
  NimBLECharacteristicCallbacks* callbacks=nullptr;
  std::vector<uint16_t> subscribers{11,22};
  void setCallbacks(NimBLECharacteristicCallbacks* c) {callbacks=c;}
  void setValue(const uint8_t* d,size_t n) {value.assign(reinterpret_cast<const char*>(d),n);}
  void setValue(const char* d) {value=d;}
  std::string getValue() const {return value;}
  NimBLEUUID getUUID() const {return NimBLEUUID(uint16_t{0});}
  bool notify(const uint8_t* d,size_t n,uint16_t h=0xffff) {
    if(h==0xffff) {for(auto s:subscribers) notifications.push_back({{d,d+n},s});}
    else notifications.push_back({{d,d+n},h});
    return true;
  }
  bool indicate(const uint8_t* d,size_t n,uint16_t h=0xffff) {
    if(h==0xffff) {for(auto s:subscribers) indications.push_back({{d,d+n},s});}
    else indications.push_back({{d,d+n},h});
    return true;
  }
};
struct NimBLEService {
  std::vector<std::unique_ptr<NimBLECharacteristic>> characteristics;
  NimBLECharacteristic* createCharacteristic(const NimBLEUUID&,int) {
    characteristics.emplace_back(new NimBLECharacteristic); return characteristics.back().get();
  }
};
class NimBLEServer;
struct NimBLEServerCallbacks {
  virtual ~NimBLEServerCallbacks()=default;
  virtual void onConnect(NimBLEServer*,NimBLEConnInfo&) {}
  virtual void onDisconnect(NimBLEServer*,NimBLEConnInfo&,int) {}
  virtual void onMTUChange(uint16_t,NimBLEConnInfo&) {}
};
struct NimBLEServer {
  int connectedCount=0;
  std::vector<std::unique_ptr<NimBLEService>> services;
  void setCallbacks(NimBLEServerCallbacks*) {}
  void advertiseOnDisconnect(bool) {}
  void start() {}
  int getConnectedCount() {return connectedCount;}
  std::vector<uint16_t> getPeerDevices() const {
    std::vector<uint16_t> peers; for(int i=0;i<connectedCount;++i) peers.push_back(uint16_t(11*(i+1))); return peers;
  }
  bool disconnect(uint16_t) {if(connectedCount>0) --connectedCount; return true;}
  NimBLEService* createService(const NimBLEUUID&) {services.emplace_back(new NimBLEService);return services.back().get();}
};
struct NimBLEAdvertising {
  bool active=false;
  bool isAdvertising() const {return active;}
  bool start() {active=true;return true;}
  void stop() {active=false;}
  void reset() {active=false;}
  void enableScanResponse(bool) {}
  void setName(const char*) {}
  void setAppearance(int) {}
  void addServiceUUID(const NimBLEUUID&) {}
  void setServiceData(const NimBLEUUID&,const uint8_t*,size_t) {}
  std::string manufacturerData;
  void setManufacturerData(const uint8_t* d,size_t n) {manufacturerData.assign(reinterpret_cast<const char*>(d),n);}
  void setMinInterval(int) {}
  void setMaxInterval(int) {}
};
struct NimBLEAdvertisedDevice {
  std::string name="Van Rysel D100";
  NimBLEAddress address{"aa:bb:cc:dd:ee:ff"};
  int rssi=-40;
  bool ftms=true;
  std::string manufacturerData;
  std::string getName() const {return name;}
  NimBLEAddress getAddress() const {return address;}
  int getRSSI() const {return rssi;}
  bool haveServiceUUID() const {return ftms;}
  bool isAdvertisingService(const NimBLEUUID&) const {return ftms;}
  bool haveManufacturerData() const {return !manufacturerData.empty();}
  std::string getManufacturerData() const {return manufacturerData;}
  NimBLEUUID getServiceUUID() const {return NimBLEUUID(0x1826);}
};
struct NimBLEScanResults {int getCount() const {return 0;}};
struct NimBLEScanCallbacks {
  virtual ~NimBLEScanCallbacks()=default;
  virtual void onResult(const NimBLEAdvertisedDevice*) {}
  virtual void onScanEnd(const NimBLEScanResults&,int) {}
};
struct NimBLEScan {
  NimBLEScanCallbacks* callbacks=nullptr;
  unsigned starts=0,clears=0;
  uint32_t duration=0;
  bool active=false;
  bool startOk=true;
  void setScanCallbacks(NimBLEScanCallbacks* c,bool) {callbacks=c;}
  void setActiveScan(bool) {}
  void setInterval(int) {}
  void setWindow(int) {}
  void clearResults() {++clears;}
  bool start(uint32_t ms,bool,bool) {++starts;duration=ms;active=startOk;return startOk;}
  void stop() {active=false;}
};
class NimBLERemoteCharacteristic;
using RemoteCallback=void(*)(NimBLERemoteCharacteristic*,uint8_t*,size_t,bool);
struct ble_gatt_error { uint16_t status; uint16_t att_handle; };
struct ble_gatt_attr { uint16_t handle; uint16_t offset; void* om; };
typedef int ble_gatt_attr_fn(uint16_t,const struct ble_gatt_error*,struct ble_gatt_attr*,void*);
struct NimBLERemoteCharacteristic {
  inline static std::map<uint16_t,NimBLERemoteCharacteristic*> byHandle;
  inline static uint16_t nextHandle=1;
  uint16_t handle=nextHandle++;
  NimBLERemoteCharacteristic() {byHandle[handle]=this;}
  ~NimBLERemoteCharacteristic() {byHandle.erase(handle);}
  NimBLERemoteCharacteristic(const NimBLERemoteCharacteristic&)=delete;
  uint16_t getHandle() const {return handle;}
  bool writable=true,notifiable=true,indicatable=true,subscribeOk=true,writeOk=true;
  // ATT write response: answered=false leaves the write pending (peer never answers).
  bool answerWrites=true;
  uint16_t writeRspStatus=0;
  ble_gatt_attr_fn* pendingCb=nullptr; void* pendingArg=nullptr;
  void answerPendingWrite(uint16_t status=0) {
    if(!pendingCb) return;
    auto cb=pendingCb; pendingCb=nullptr; ble_gatt_error e{status,handle}; cb(1,&e,nullptr,pendingArg);
  }
  RemoteCallback callback=nullptr;
  std::vector<std::vector<uint8_t>> writes;
  std::function<void()> afterWrite; // Simulates a peer response arriving before writeValue returns.
  bool canWrite() const {return writable;}
  bool canNotify() const {return notifiable;}
  bool canIndicate() const {return indicatable;}
  bool subscribe(bool,RemoteCallback c) {callback=c;return subscribeOk;}
  bool writeValue(uint8_t* d,size_t n,bool) {
    writes.push_back({d,d+n});
    if(afterWrite) {auto hook=afterWrite; afterWrite=nullptr; hook();}
    return writeOk;
  }
};
struct NimBLERemoteService {
  NimBLERemoteCharacteristic data,control;
  NimBLERemoteCharacteristic* getCharacteristic(const NimBLEUUID& id) {return id.toString()=="2AD2"?&data:&control;}
};
struct ble_gap_upd_params {};
class NimBLEClient;
struct NimBLEClientCallbacks {
  virtual ~NimBLEClientCallbacks()=default;
  virtual void onConnect(NimBLEClient*) {}
  virtual void onDisconnect(NimBLEClient*,int) {}
  virtual void onMTUChange(NimBLEClient*,uint16_t) {}
  virtual bool onConnParamsUpdateRequest(NimBLEClient*,const ble_gap_upd_params*) {return true;}
};
// Asynchronous write, as in NimBLE: the ATT response reaches cb later (here: at once,
// unless the characteristic is set not to answer).
inline int ble_gattc_write_flat(uint16_t,uint16_t attr,const void* data,uint16_t len,ble_gatt_attr_fn* cb,void* arg) {
  auto it=NimBLERemoteCharacteristic::byHandle.find(attr);
  if(it==NimBLERemoteCharacteristic::byHandle.end()) return 1;
  auto* c=it->second;
  if(!c->writeOk) return 1;
  auto* d=static_cast<const uint8_t*>(data);
  c->writes.push_back({d,d+len});
  c->pendingCb=cb; c->pendingArg=arg;
  if(c->answerWrites) c->answerPendingWrite(c->writeRspStatus);
  if(c->afterWrite) {auto hook=c->afterWrite; c->afterWrite=nullptr; hook();}
  return 0;
}
struct NimBLEClient {
  NimBLEClientCallbacks* callbacks=nullptr;
  uint16_t getConnHandle() const {return 1;}
  NimBLERemoteService service;
  bool connectOk=true;
  void setClientCallbacks(NimBLEClientCallbacks* c,bool) {callbacks=c;}
  void setConnectionParams(int,int,int,int) {}
  void setConnectTimeout(int) {}
  bool connect(NimBLEAddress) {return connectOk;}
  NimBLERemoteService* getService(const NimBLEUUID&) {return &service;}
  bool disconnectCompletes=true; // false: the link never reports the disconnect
  unsigned disconnectCalls=0;
  void disconnect() {++disconnectCalls; if(disconnectCompletes && callbacks) callbacks->onDisconnect(this,0);}
};
struct NimBLEDevice {
  inline static NimBLEAdvertising advertising;
  inline static NimBLEScan scan;
  inline static NimBLEServer server;
  inline static unsigned initCalls=0;
  static void init(const char*) {++initCalls;}
  static void setPower(int) {}
  static void setMTU(int) {}
  static NimBLEAdvertising* getAdvertising() {return &advertising;}
  static NimBLEScan* getScan() {return &scan;}
  static NimBLEServer* createServer() {return &server;}
  static NimBLEClient* createClient() {return new NimBLEClient;}
  static void deleteClient(NimBLEClient* c) {delete c;}
};
