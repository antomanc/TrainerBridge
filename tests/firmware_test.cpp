// Host regression tests: runs the real sketch and helper modules against Arduino/NimBLE
// test doubles. Tests share the firmware's global state and run in order, as one session:
// boot, scan, connect, ride, then repeated trainer disconnects.
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <vector>
#include <Preferences.h>
#include "../TrainerBridge/TrainerBridge.ino"

// Unlike assert(), stays active under NDEBUG and names the failing test.
static const char* currentTest = "";
#define CHECK(cond) do { if(!(cond)) { \
  std::fprintf(stderr,"FAIL %s\n  %s:%d: CHECK(%s)\n",currentTest,__FILE__,__LINE__,#cond); \
  std::exit(1); } } while(0)

using Bytes = std::vector<uint8_t>;
static constexpr uint16_t APP = 11;    // e.g. Zwift
static constexpr uint16_t GARMIN = 22; // second subscriber

// ---------- helpers: drive firmware callbacks through the public NimBLE interfaces ----------

static NimBLEScan* scanner() { return NimBLEDevice::getScan(); }
static NimBLEAdvertisedDevice trainer;

static void advertise(const NimBLEAdvertisedDevice& device) {
  static_cast<NimBLEScanCallbacks*>(&realScanCallbacks)->onResult(&device);
}
static void completeScan() {
  static_cast<NimBLEScanCallbacks*>(&realScanCallbacks)->onScanEnd(NimBLEScanResults{},0);
}
static void disconnectTrainer() {
  static_cast<NimBLEClientCallbacks*>(&realClientCallbacks)->onDisconnect(realClient,19);
}
static void disconnectApp(uint16_t handle) {
  NimBLEConnInfo info(handle);
  static_cast<NimBLEServerCallbacks*>(&proxyServerCallbacks)->onDisconnect(proxyServer,info,19);
}
static void subscribeChr(NimBLECharacteristic* chr,uint16_t handle,uint16_t subValue=1) {
  NimBLEConnInfo info(handle);
  if(chr && chr->callbacks) chr->callbacks->onSubscribe(chr,info,subValue);
}
static void subscribeBothClients() {
  for(auto* c:{virtualCpsMeasurementChr,virtualCscMeasurementChr,virtualIndoorBikeDataChr,virtualStatusChr}) {
    subscribeChr(c,APP,1);
    subscribeChr(c,GARMIN,1);
  }
}
static void writeCp(const Bytes& data,uint16_t handle=APP) {
  virtualControlPointChr->setValue(data.data(),data.size());
  NimBLEConnInfo info(handle);
  static_cast<NimBLECharacteristicCallbacks*>(&virtualControlPointCallbacks)->onWrite(virtualControlPointChr,info);
}
static void reply(uint8_t opcode,uint8_t result=FTMS_CP_RES_SUCCESS) {
  uint8_t bytes[]={FTMS_CP_OP_RESPONSE_CODE,opcode,result};
  realControlPointCallback(nullptr,bytes,sizeof(bytes),false);
}
static void clearDeliveries() {
  for(auto* c:{virtualCpsMeasurementChr,virtualCscMeasurementChr,virtualIndoorBikeDataChr,virtualStatusChr,virtualControlPointChr}) {
    c->notifications.clear(); c->indications.clear();
  }
}
static size_t cpIndications() { return virtualControlPointChr->indications.size(); }
static bool lastCpIs(uint8_t opcode,uint8_t result,uint16_t handle) {
  if(virtualControlPointChr->indications.empty()) return false;
  const auto& d=virtualControlPointChr->indications.back();
  return d.handle==handle && d.bytes==Bytes{FTMS_CP_OP_RESPONSE_CODE,opcode,result};
}
static const Bytes& lastTrainerWrite() { return realControlPointChr->writes.back(); }
static void reconnectTrainer() {
  testNow=lastScanAt; loop();
  advertise(trainer); loop();
  CHECK(realConnected && proxyReady);
}
// After a (re)connect: answer Request Control and the replayed target, if any.
static void settleControlOnConnect() {
  CHECK(lastTrainerWrite()==Bytes{FTMS_CP_OP_REQUEST_CONTROL});
  reply(FTMS_CP_OP_REQUEST_CONTROL);
  processQueuedCommands();
  if(cpTxState==CpTxState::WAITING_RESPONSE) reply(pendingCp.opcode);
  CHECK(cpTxState==CpTxState::IDLE && commandQueue.isEmpty());
}

// ---------- tests ----------

static void moduleSelfChecks() {
  CHECK(TrainerMatcher::selfCheck());
  CHECK(StatusLed::selfCheck());
  CHECK(VirtualSpeedModel::selfCheck());
  CHECK(SettingsStore::selfCheck());
}

static void bootStartsAnEightSecondScan() {
  setup();
  CHECK(NimBLEDevice::initCalls==1);
  loop();
  CHECK(scanning && scanner()->starts==1 && scanner()->duration==8000 && scanner()->clears==1);
}

static void bootConfiguresBoardPins() {
#if BOARD_HAS_RGB_STATUS_LED
  CHECK(BOOT_BUTTON_PIN==39 && testPinMode[39]==INPUT); // no internal pull-up on GPIO 39
  CHECK(!ENABLE_STATUS_LED && testRgb.pin==27);
#else
  CHECK(BOOT_BUTTON_PIN==0 && testPinMode[0]==INPUT_PULLUP);
  CHECK(ENABLE_STATUS_LED && testPinMode[STATUS_LED_PIN]==OUTPUT && testRgb.writes==0);
#endif
}

static void bootUsesUniqueNameAndBridgeMarker() {
  CHECK(std::string(deviceName)=="TrainerBridge-A1B2"); // last two bytes of the BT MAC
  CHECK(NimBLEDevice::advertising.manufacturerData==std::string("\xff\xffTB",4));
  CHECK(settings.get().trainerMac[0]==0 && settings.get().trainerName[0]==0); // automatic
}

static void ignoresOtherDevicesAndRetriesAfterThreeSeconds() {
  NimBLEAdvertisedDevice other; other.name="Heart rate strap"; other.ftms=false;
  advertise(other);
  NimBLEAdvertisedDevice bridge; bridge.name="Renamed bridge"; bridge.rssi=-10;
  bridge.address=NimBLEAddress("11:11:11:11:11:11"); bridge.manufacturerData=std::string("\xff\xffTB",4);
  advertise(bridge); // Another TrainerBridge advertises FTMS too: never a candidate.
  CHECK(!doConnectReal && scanning && !haveCandidate);
  completeScan();
  CHECK(doScan && !scanning);
  const auto retry=lastScanAt;
  testNow=retry-1; loop(); CHECK(scanner()->starts==1);
  testNow=retry;   loop(); CHECK(scanner()->starts==2);
}

static void picksClosestTrainerAndRemembersIt() {
  NimBLEAdvertisedDevice far; far.name="Neighbour trainer"; far.rssi=-85;
  far.address=NimBLEAddress("22:22:22:22:22:22");
  advertise(far);
  advertise(trainer); // rssi -40: closer
  advertise(far);
  CHECK(!doConnectReal && scanning); // Automatic mode waits for the whole scan.
  completeScan();
  CHECK(doConnectReal && !doScan);
  CHECK(realTrainerAddress.toString()==trainer.address.toString());
  loop();
  CHECK(realConnected && proxyReady && realClient);
  CHECK(std::string(settings.get().trainerMac)==trainer.address.toString());
  CHECK(std::get<std::string>(Preferences::store["trainerbridge"]["trainer_mac"])==trainer.address.toString());
  CHECK(!settings.get().trainerPinned); // learned, not pinned by the user
  CHECK(realIndoorBikeDataChr->callback==realIndoorBikeDataCallback);
  CHECK(realControlPointChr->callback==realControlPointCallback);
}

static void requestsTrainerControlOnConnect() {
  CHECK(cpTxState==CpTxState::WAITING_RESPONSE);
  CHECK(pendingCp.opcode==FTMS_CP_OP_REQUEST_CONTROL && pendingCp.retriesLeft==CP_MAX_RETRIES);
  CHECK((realControlPointChr->writes==std::vector<Bytes>{{FTMS_CP_OP_REQUEST_CONTROL}}));
  reply(FTMS_CP_OP_REQUEST_CONTROL); // Not an app transaction: nothing is forwarded.
  CHECK(cpIndications()==0 && cpTxState==CpTxState::IDLE && trainerControlAcquired);
}

static void forwardsAppRequestUntilTrainerGrantsControl() {
  trainerControlAcquired=false;
  const auto indications=cpIndications();
  writeCp({FTMS_CP_OP_REQUEST_CONTROL},APP);
  CHECK(cpIndications()==indications && commandQueue.count()==1);
  processQueuedCommands();
  CHECK(lastTrainerWrite()==Bytes{FTMS_CP_OP_REQUEST_CONTROL});
  CHECK(cpIndications()==indications && cpTxState==CpTxState::WAITING_RESPONSE);
  reply(FTMS_CP_OP_REQUEST_CONTROL);
  CHECK(trainerControlAcquired);
  CHECK(lastCpIs(FTMS_CP_OP_REQUEST_CONTROL,FTMS_CP_RES_SUCCESS,APP));
  CHECK(cpTxState==CpTxState::IDLE);
}

static void pausesAdvertisingAtTwoClients() {
  proxyServer->connectedCount=2; loop(); CHECK(!NimBLEDevice::advertising.active);
  proxyServer->connectedCount=1; testNow+=500; loop(); CHECK(NimBLEDevice::advertising.active);
}

static void sendsIdenticalTelemetryToEverySubscriber() {
  subscribeBothClients();
  clearDeliveries();
  uint8_t telemetry[]={0x40,0,0,0,200,0}; // Speed and instantaneous power.
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  for(auto* c:{virtualCpsMeasurementChr,virtualCscMeasurementChr,virtualIndoorBikeDataChr}) {
    CHECK(c->notifications.size()==2);
    CHECK(c->notifications[0].handle==APP && c->notifications[1].handle==GARMIN);
    CHECK(c->notifications[0].bytes==c->notifications[1].bytes);
  }
  CHECK(readS16(virtualCpsMeasurementChr->notifications[0].bytes.data(),2)==200);
  CHECK(readS16(virtualIndoorBikeDataChr->notifications[0].bytes.data(),7)==200);
}

static void deliversNotificationsOnlyToSubscribedClients() {
  subscribeChr(virtualCpsMeasurementChr,APP,0);
  subscribeChr(virtualCscMeasurementChr,APP,0);
  subscribeChr(virtualIndoorBikeDataChr,GARMIN,0);
  clearDeliveries();
  uint8_t telemetry[]={0x40,0,0,0,200,0};
  testNow+=100;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  CHECK(virtualCpsMeasurementChr->notifications.size()==1 && virtualCpsMeasurementChr->notifications[0].handle==GARMIN);
  CHECK(virtualCscMeasurementChr->notifications.size()==1 && virtualCscMeasurementChr->notifications[0].handle==GARMIN);
  CHECK(virtualIndoorBikeDataChr->notifications.size()==1 && virtualIndoorBikeDataChr->notifications[0].handle==APP);
  subscribeBothClients();
}

static void forwardsCadenceWhenPresent() {
  virtualSpeedModel.reset();
  clearDeliveries();
  // Flags 0x0044: Instantaneous Speed (bit 0 clear) + Instantaneous Cadence (0x04) + Instantaneous Power (0x40)
  // Speed = 0, Cadence = 180 (90.0 rpm in 0.5 rpm units), Power = 200 W
  uint8_t telemetry[]={0x44,0x00, 0x00,0x00, 180,0x00, 200,0x00};
  const auto start=testNow;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  testNow+=250;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  testNow+=250;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  testNow+=250;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  CHECK(virtualIndoorBikeDataChr->notifications.size()==8);
  const auto& pkt=virtualIndoorBikeDataChr->notifications[0].bytes;
  CHECK(pkt.size()==11);
  CHECK(readU16(pkt.data(),0)==(FTMS_IBD_FLAG_INST_CADENCE|FTMS_IBD_FLAG_TOTAL_DISTANCE|FTMS_IBD_FLAG_INST_POWER));
  CHECK(readU16(pkt.data(),4)==180);
  CHECK(readS16(pkt.data(),9)==200);

  CHECK(virtualCscMeasurementChr->notifications.size()==8);
  CHECK(virtualCpsMeasurementChr->notifications.size()==8);
  // At 90 rpm the first revolution ends 667 ms after the first sample.
  const uint16_t eventTime=uint16_t((start+667)*1024ULL/1000);
  const auto& csc=virtualCscMeasurementChr->notifications[6].bytes;
  CHECK(csc.size()==11);
  CHECK(csc[0]==(CSC_MEASUREMENT_WHEEL_REV_PRESENT|CSC_MEASUREMENT_CRANK_REV_PRESENT));
  CHECK(readU16(csc.data(),7)==1);
  CHECK(readU16(csc.data(),9)==eventTime);

  const auto& cps=virtualCpsMeasurementChr->notifications[6].bytes;
  CHECK(cps.size()==14);
  CHECK(readU16(cps.data(),0)==(CPS_MEASUREMENT_FLAG_WHEEL_REV_DATA|CPS_MEASUREMENT_FLAG_CRANK_REV_DATA));
  CHECK(readU16(cps.data(),10)==1);
  CHECK(readU16(cps.data(),12)==eventTime);
}

static void omitsCrankFieldsWhenCadenceDisappears() {
  clearDeliveries();
  uint8_t telemetry[]={0x40,0,0,0,200,0};
  testNow+=250;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  const auto& csc=virtualCscMeasurementChr->notifications.at(0).bytes;
  const auto& cps=virtualCpsMeasurementChr->notifications.at(0).bytes;
  CHECK(csc.size()==7 && csc[0]==0x01);
  CHECK(cps.size()==10 && readU16(cps.data(),0)==0x10);
}

static void relaysCrankWithoutVirtualWheel() {
  virtualSpeedModel.reset();
  virtualSpeedModel.updateCadence(180,1000);
  virtualSpeedModel.updateCadence(180,2000);
  cfgVirtualSpeed=false;
  clearDeliveries();
  notifyBoth(200,true,180);
  const auto& cps=virtualCpsMeasurementChr->notifications.at(0).bytes;
  CHECK(cps.size()==8 && readU16(cps.data(),0)==0x20);
  CHECK(readU16(cps.data(),4)==1);
  CHECK(readU16(cps.data(),6)==virtualSpeedModel.getLastCrankEventTime1024());
  CHECK(virtualCscMeasurementChr->notifications.empty());
  notifyBoth(200);
  CHECK(virtualCpsMeasurementChr->notifications.back().bytes==Bytes({0,0,200,0}));
  cfgVirtualSpeed=true;
}

static void skipsCrankRevolutionsDuringTelemetryGaps() {
  VirtualSpeedModel model;
  model.updateCadence(120,0);
  model.updateCadence(120,1500);
  CHECK(model.getCumulativeCrankRevs()==1);
  model.stop(1600);
  model.updateCadence(120,2600);
  model.updateCadence(120,3100);
  CHECK(model.getCumulativeCrankRevs()==1);
  CHECK(model.getLastCrankEventTime1024()==1024);
  model.updateCadence(120,3100+POWER_STALE_TIMEOUT_MS);
  CHECK(model.getCumulativeCrankRevs()==1);
}

static void forwardsTrainerSpeedAndDistanceWhenPresent() {
  virtualSpeedModel.reset();
  clearDeliveries();
  testNow=2000;
  // 30.00 km/h, 90 rpm, 1234 m total distance, and 200 W.
  uint8_t telemetry[]={0x54,0x00, 0xB8,0x0B, 180,0x00, 0xD2,0x04,0x00, 200,0x00};

  // Default speed_source=virtual ignores trainer speed/distance and models from watts.
  CHECK(!cfgTrainerSpeed);
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  CHECK(virtualSpeedModel.getDistanceMeters()==0);
  CHECK(virtualSpeedModel.getSpeedKmh()>32.0f);

  // With speed_source=trainer enabled, trainer speed and distance are relayed.
  virtualSpeedModel.reset();
  clearDeliveries();
  cfgTrainerSpeed=true;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);

  const auto& app=virtualIndoorBikeDataChr->notifications[0].bytes;
  CHECK(app.size()==11);
  CHECK(readU16(app.data(),2)==3000);
  CHECK(readU16(app.data(),4)==180);
  CHECK(readU24(app.data(),6)==1234);

  CHECK(virtualSpeedModel.getSpeedKmh()>=29.99f && virtualSpeedModel.getSpeedKmh()<=30.01f);
  CHECK(virtualSpeedModel.getDistanceMeters()==1234);
  const auto& cps=virtualCpsMeasurementChr->notifications[0].bytes;
  CHECK(readU32(cps.data(),4)==588);
  const auto& csc=virtualCscMeasurementChr->notifications[0].bytes;
  CHECK(readU32(csc.data(),1)==588);
  cfgTrainerSpeed=false;
}

static void keepsWheelCountersMonotonicAcrossTrainerResetsAndSubRevSteps() {
  VirtualSpeedModel model;
  // Start at 100 m (47.71 revs with 2.096 m wheel).
  model.update(200, 1000, true, 1800, true, 100);
  CHECK(model.getCumulativeRevs()==47);
  uint16_t t1=model.getLastWheelEventTime1024();

  // +1 m crosses revolution 48: timestamp must advance.
  model.update(200, 1250, true, 1800, true, 101);
  CHECK(model.getCumulativeRevs()==48);
  uint16_t t2=model.getLastWheelEventTime1024();
  CHECK((uint16_t)(t2-t1)>0 && (uint16_t)(t2-t1)<1024);

  // +1 m (102 m -> 48.66 revs) does NOT complete a revolution, even if speed drops:
  // wheel event time must remain unchanged (never advance or move backward).
  model.update(180, 1500, true, 1400, true, 102);
  CHECK(model.getCumulativeRevs()==48);
  CHECK(model.getLastWheelEventTime1024()==t2);

  // Trainer resets odometer to 0 mid-ride, then rides 5 m: counters must keep going up.
  const uint32_t revsBeforeReset=model.getCumulativeRevs();
  const uint32_t distBeforeReset=model.getDistanceMeters();
  model.update(200, 1750, true, 2500, true, 0);
  CHECK(model.getCumulativeRevs()==revsBeforeReset);
  CHECK(model.getDistanceMeters()==distBeforeReset);
  model.update(200, 2000, true, 2500, true, 5);
  CHECK(model.getCumulativeRevs()>revsBeforeReset);
  CHECK(model.getDistanceMeters()==distBeforeReset+5);

  // Trainer disconnects (stop) and reconnects with odometer at 0: re-baselines cleanly.
  const uint32_t revsBeforeStop=model.getCumulativeRevs();
  const uint32_t distBeforeStop=model.getDistanceMeters();
  model.stop(2250);
  model.update(200, 3000, true, 2500, true, 0);
  CHECK(model.getCumulativeRevs()==revsBeforeStop);
  model.update(200, 3250, true, 2500, true, 3);
  CHECK(model.getCumulativeRevs()>revsBeforeStop);
  CHECK(model.getDistanceMeters()==distBeforeStop+3);
}

static void fallsBackToVirtualWhenTrainerSpeedIsZeroOrAbsent() {
  VirtualSpeedModel model;
  // Trainer sends speed field = 0 while rider is pedalling at 200 W: fall back to virtual model.
  model.update(200, 1000, true, 0, false, 0);
  CHECK(model.getSpeedKmh()>30.0f);

  // When watts drop to 0 and trainer reports speed 0, speed goes to 0 cleanly.
  model.update(0, 1250, true, 0, false, 0);
  CHECK(model.getSpeedMps()==0.0f);

  // Speed present (36.00 km/h = 10 m/s), distance absent: integrates distance from trainer speed.
  model.reset();
  model.update(200, 1000, true, 3600, false, 0);
  model.update(200, 2000, true, 3600, false, 0);
  CHECK(model.getDistanceMeters()==10);
}

static void staleWatchdogZeroesPowerWithoutStoppingStatus() {
  clearDeliveries();
  uint8_t telemetry[]={0x40,0,0,0,200,0};
  testNow+=100;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true);
  CHECK(powerFilter.getLastOutput()==200);
  clearDeliveries();
  testNow+=POWER_STALE_TIMEOUT_MS+1;
  loop();
  CHECK(powerFilter.getLastOutput()==0 && virtualSpeedModel.getSpeedMps()==0);
  CHECK(virtualStatusChr->notifications.empty());
  CHECK(readS16(virtualIndoorBikeDataChr->notifications.back().bytes.data(),7)==0);
}

static void rejectsTruncatedTelemetry() {
  uint8_t telemetry[]={0x40,0,0,0,200,0};
  int16_t parsed=0;
  CHECK(!parseRealIndoorBikeData(telemetry,5,parsed));
  CHECK(!parseRealIndoorBikeData(telemetry,1,parsed));
}

static void answersControlAndResetLocally() {
  clearDeliveries();
  writeCp({FTMS_CP_OP_REQUEST_CONTROL});
  CHECK(lastCpIs(FTMS_CP_OP_REQUEST_CONTROL,FTMS_CP_RES_SUCCESS,APP));
  writeCp({FTMS_CP_OP_RESET});
  CHECK(lastCpIs(FTMS_CP_OP_RESET,FTMS_CP_RES_SUCCESS,APP));
  CHECK(commandQueue.isEmpty());
}

static void startIsAnsweredLocallyAndForwardedToTrainer() {
  writeCp({FTMS_CP_OP_START_RESUME});
  CHECK(lastCpIs(FTMS_CP_OP_START_RESUME,FTMS_CP_RES_SUCCESS,APP));
  const auto indications=cpIndications();
  processQueuedCommands();
  CHECK(lastTrainerWrite()==Bytes{FTMS_CP_OP_START_RESUME});
  reply(FTMS_CP_OP_START_RESUME);
  CHECK(cpIndications()==indications && cpTxState==CpTxState::IDLE); // App already has its answer.
}

static void rejectsEmptyAndOversizedWrites() {
  const auto indications=cpIndications();
  writeCp({});
  CHECK(cpIndications()==indications);
  writeCp(Bytes(21,FTMS_CP_OP_SET_TARGET_POWER),GARMIN);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_INVALID_PARAMETER,GARMIN));
}

static void forwardsErgTargetAndRoutesResponseToSender() {
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,250,0},GARMIN);
  processQueuedCommands();
  CHECK(cpTxState==CpTxState::WAITING_RESPONSE);
  CHECK((lastTrainerWrite()==Bytes{FTMS_CP_OP_SET_TARGET_POWER,250,0}));
  const auto indications=cpIndications();
  reply(FTMS_CP_OP_START_RESUME); // Wrong opcode: does not complete the transaction.
  CHECK(cpTxState==CpTxState::WAITING_RESPONSE && cpIndications()==indications);
  const auto statuses=virtualStatusChr->notifications.size();
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,GARMIN));
  CHECK(cpTxState==CpTxState::IDLE && activeTargetPower==250);
  CHECK(virtualStatusChr->notifications.size()==statuses+2);
  // Release GARMIN ERG ownership so subsequent tests from APP can take control.
  writeCp({FTMS_CP_OP_RESET},GARMIN);
}

static void protectsActiveErgOwnerFromOtherClientCommands() {
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,240,0},APP);
  processQueuedCommands();
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,APP));
  const auto writesBefore=realControlPointChr->writes.size();

  // Conflicting simulation & stop commands from GARMIN are acked locally without touching the trainer.
  writeCp({FTMS_CP_OP_SET_INDOOR_BIKE_SIM,0,0,1,0,4,32},GARMIN);
  CHECK(lastCpIs(FTMS_CP_OP_SET_INDOOR_BIKE_SIM,FTMS_CP_RES_SUCCESS,GARMIN));
  writeCp({FTMS_CP_OP_STOP_PAUSE,1},GARMIN);
  CHECK(lastCpIs(FTMS_CP_OP_STOP_PAUSE,FTMS_CP_RES_SUCCESS,GARMIN));
  processQueuedCommands();
  CHECK(realControlPointChr->writes.size()==writesBefore);

  // Active ERG owner itself can still drop target power (e.g. 30/15s rest interval).
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,120,0},APP);
  processQueuedCommands();
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,APP));
  CHECK(activeTargetPower==120);
  CHECK(realControlPointChr->writes.size()==writesBefore+1);

  // Release ERG ownership cleanly.
  writeCp({FTMS_CP_OP_RESET},APP);
}

static void lastClientToSetTargetPowerOwnsErg() {
  // Garmin sets a target first: it must not lock the workout app out.
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,150,0},GARMIN);
  processQueuedCommands(); reply(FTMS_CP_OP_SET_TARGET_POWER);
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,200,0},APP);
  processQueuedCommands();
  CHECK((lastTrainerWrite()==Bytes{FTMS_CP_OP_SET_TARGET_POWER,200,0}));
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,APP) && activeTargetPower==200);
  // Garmin's simulation update no longer reaches the trainer.
  const auto writes=realControlPointChr->writes.size();
  writeCp({FTMS_CP_OP_SET_INDOOR_BIKE_SIM,0,0,1,0,4,32},GARMIN);
  processQueuedCommands();
  CHECK(realControlPointChr->writes.size()==writes);
  writeCp({FTMS_CP_OP_RESET},APP);
}

static void retriesControlCommandOnWriteFailAndTimeout() {
  const auto indications=cpIndications();
  // First write fails, retry succeeds.
  realControlPointChr->writeOk=false;
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,170,0},APP);
  processQueuedCommands();
  CHECK(cpIndications()==indications); // Not failed to app yet; queued for retry.
  realControlPointChr->writeOk=true;
  processQueuedCommands();
  CHECK(cpTxState==CpTxState::WAITING_RESPONSE);
  // First confirmation times out, retry succeeds.
  testNow+=CP_TIMEOUT_MS+1;
  processQueuedCommands();
  CHECK(cpIndications()==indications); // Still retrying instead of failing app.
  processQueuedCommands();
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,APP));
  CHECK(activeTargetPower==170);
}

static void reacquiresControlOnControlNotPermittedAndRetries() {
  const auto indications=cpIndications();
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,190,0},APP);
  processQueuedCommands();
  // Trainer rejects with CONTROL_NOT_PERMITTED: bridge must re-request control then retry.
  reply(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_CONTROL_NOT_PERMITTED);
  CHECK(cpIndications()==indications);
  processQueuedCommands();
  CHECK((lastTrainerWrite()==Bytes{FTMS_CP_OP_REQUEST_CONTROL}));
  reply(FTMS_CP_OP_REQUEST_CONTROL,FTMS_CP_RES_SUCCESS);
  processQueuedCommands();
  CHECK((lastTrainerWrite()==Bytes{FTMS_CP_OP_SET_TARGET_POWER,190,0}));
  reply(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,APP));
  CHECK(activeTargetPower==190);
}

static void forwardsSimulationParameters() {
  writeCp({FTMS_CP_OP_SET_INDOOR_BIKE_SIM,0,0,1,0,4,32});
  processQueuedCommands(); reply(FTMS_CP_OP_SET_INDOOR_BIKE_SIM);
  CHECK(lastCpIs(FTMS_CP_OP_SET_INDOOR_BIKE_SIM,FTMS_CP_RES_SUCCESS,APP));
  CHECK(virtualStatusChr->notifications.back().bytes.size()==7);
}

static void handlesResponseArrivingBeforeWriteReturns() {
  realControlPointChr->afterWrite=[]{ reply(FTMS_CP_OP_SET_TARGET_POWER); };
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,220,0});
  processQueuedCommands();
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,APP));
  CHECK(cpTxState==CpTxState::IDLE && activeTargetPower==220);
}

static void forwardsTrainerFailureWithoutStatusChange() {
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,100,0});
  processQueuedCommands();
  const auto statuses=virtualStatusChr->notifications.size();
  reply(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_OPERATION_FAILED);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_OPERATION_FAILED,APP));
  CHECK(virtualStatusChr->notifications.size()==statuses && activeTargetPower==220);
}

static void failsWhenTrainerWriteFails() {
  realControlPointChr->writeOk=false;
  writeCp({FTMS_CP_OP_STOP_PAUSE,1}); processQueuedCommands();
  CHECK(lastCpIs(FTMS_CP_OP_STOP_PAUSE,FTMS_CP_RES_OPERATION_FAILED,APP));
  CHECK(cpTxState==CpTxState::IDLE);
  realControlPointChr->writeOk=true;
}

static void timesOutAndDropsLateResponse() {
  writeCp({FTMS_CP_OP_STOP_PAUSE,1}); processQueuedCommands();
  testNow+=CP_TIMEOUT_MS+1; processQueuedCommands();
  CHECK(lastCpIs(FTMS_CP_OP_STOP_PAUSE,FTMS_CP_RES_OPERATION_FAILED,APP));
  const auto indications=cpIndications();
  reply(FTMS_CP_OP_STOP_PAUSE);
  CHECK(cpIndications()==indications && cpTxState==CpTxState::IDLE);
}

static void departedAppGetsNoResponseAndOthersGetNoBroadcast() {
  const auto indications=cpIndications();
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,150,0}); processQueuedCommands();
  disconnectApp(APP);
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(cpIndications()==indications);

  writeCp({FTMS_CP_OP_SET_TARGET_POWER,160,0}); processQueuedCommands();
  disconnectApp(APP);
  testNow+=CP_TIMEOUT_MS+1; processQueuedCommands();
  CHECK(cpIndications()==indications && cpTxState==CpTxState::TIMED_OUT);
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(cpTxState==CpTxState::IDLE);
  // Re-subscribe APP for subsequent reconnect tests.
  subscribeBothClients();
}

static void survivesTwentyTrainerReconnects() {
  auto* client=realClient;
  for(int cycle=0;cycle<20;++cycle) {
    writeCp({FTMS_CP_OP_SET_INDOOR_BIKE_SIM,0,0,1,0,4,32});
    processQueuedCommands();
    CHECK(cpTxState==CpTxState::WAITING_RESPONSE);
    writeCp({FTMS_CP_OP_STOP_PAUSE,1},GARMIN);
    CHECK(!commandQueue.isEmpty());
    clearDeliveries();
    disconnectTrainer();
    CHECK(!realConnected && !proxyReady && !realIndoorBikeDataChr && !realControlPointChr);
    CHECK(commandQueue.isEmpty() && cpTxState==CpTxState::IDLE);

    // In-flight and queued commands fail immediately, each to its sender.
    CHECK(cpIndications()==2);
    CHECK((virtualControlPointChr->indications[0].bytes==Bytes{FTMS_CP_OP_RESPONSE_CODE,FTMS_CP_OP_SET_INDOOR_BIKE_SIM,FTMS_CP_RES_OPERATION_FAILED}));
    CHECK(virtualControlPointChr->indications[0].handle==APP);
    CHECK(lastCpIs(FTMS_CP_OP_STOP_PAUSE,FTMS_CP_RES_OPERATION_FAILED,GARMIN));

    // Riders see zero power instead of a frozen value.
    CHECK(powerFilter.getLastOutput()==0 && virtualSpeedModel.getSpeedMps()==0);
    CHECK(readS16(virtualCpsMeasurementChr->notifications.back().bytes.data(),2)==0);
    CHECK(readS16(virtualIndoorBikeDataChr->notifications.back().bytes.data(),7)==0);
    CHECK(!NimBLEDevice::advertising.active && doScan);

    writeCp({FTMS_CP_OP_SET_TARGET_POWER,200,0});
    CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_OPERATION_FAILED,APP));

    const auto starts=scanner()->starts;
    testNow=lastScanAt-1; loop(); CHECK(scanner()->starts==starts);
    testNow=lastScanAt;   loop(); CHECK(scanner()->starts==starts+1);
    advertise(trainer);
    loop();
    CHECK(realConnected && proxyReady && realClient==client);
    CHECK(NimBLEDevice::initCalls==1);
  }
}

static void restoresLastTargetAfterTrainerReconnect() {
  settleControlOnConnect();
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,210,0},APP);
  processQueuedCommands(); reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(activeTargetPower==210);
  disconnectTrainer();
  reconnectTrainer();
  CHECK(lastTrainerWrite()==Bytes{FTMS_CP_OP_REQUEST_CONTROL});
  reply(FTMS_CP_OP_REQUEST_CONTROL);
  const auto indications=cpIndications();
  processQueuedCommands();
  CHECK((lastTrainerWrite()==Bytes{FTMS_CP_OP_SET_TARGET_POWER,210,0}));
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(cpTxState==CpTxState::IDLE && activeTargetPower==210);
  CHECK(cpIndications()==indications); // Replay has no app recipient.
}

static void silentTrainerIsReconnectedThenBridgeRestarts() {
  // Trainer stops streaming while the link still looks up: reconnect.
  const auto calls=realClient->disconnectCalls;
  testNow+=TRAINER_SILENCE_RECONNECT_MS-1; loop();
  CHECK(realConnected && realClient->disconnectCalls==calls);
  testNow+=2; loop();
  CHECK(!realConnected && realClient->disconnectCalls==calls+1 && doScan);
  reconnectTrainer();
  settleControlOnConnect();

  // A disconnect that never completes ends in a restart.
  realClient->disconnectCompletes=false;
  testNow+=TRAINER_SILENCE_RECONNECT_MS+1; loop();
  CHECK(realConnected && restartCalls==0);
  testNow+=TRAINER_RECONNECT_STUCK_MS+1; loop();
  CHECK(restartCalls==1);
  realClient->disconnectCompletes=true;
  disconnectTrainer();
  reconnectTrainer();
  settleControlOnConnect();
}

static void unansweredWriteRebuildsTrainerLink() {
  auto* control=realControlPointChr;
  control->answerWrites=false;
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,230,0},APP);
  processQueuedCommands();
  testNow+=CP_TIMEOUT_MS+1; processQueuedCommands(); // Times out, retry queued.
  const auto writes=realControlPointChr->writes.size();
  processQueuedCommands();
  CHECK(realControlPointChr->writes.size()==writes); // Never two ATT requests at once.
  uint8_t telemetry[]={0x40,0,0,0,200,0};
  testNow+=CP_WRITE_STUCK_MS+1;
  realIndoorBikeDataCallback(nullptr,telemetry,sizeof(telemetry),true); // Telemetry still flows.
  processQueuedCommands();
  CHECK(!realConnected);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_OPERATION_FAILED,APP));
  control->answerWrites=true;
  reconnectTrainer();
  settleControlOnConnect();
}

static void rejectedWriteResponseIsRetried() {
  realControlPointChr->writeRspStatus=0x0103;
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,180,0},APP);
  processQueuedCommands();
  realControlPointChr->writeRspStatus=0;
  processQueuedCommands(); // Notices the failure, requeues.
  processQueuedCommands(); // Sends the retry.
  CHECK((lastTrainerWrite()==Bytes{FTMS_CP_OP_SET_TARGET_POWER,180,0}));
  reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(lastCpIs(FTMS_CP_OP_SET_TARGET_POWER,FTMS_CP_RES_SUCCESS,APP) && activeTargetPower==180);
}

static void failedConnectOrSubscribeReturnsToScanning() {
  disconnectTrainer(); realClient->connectOk=false; doConnectReal=true;
  loop(); CHECK(!realClient && !realConnected && doScan);
  realClient=NimBLEDevice::createClient();
  realClient->service.data.subscribeOk=false; doConnectReal=true;
  loop(); CHECK(!realClient && !proxyReady && doScan);
}

static void retriesScanWhenScanStartFails() {
  scanner()->startOk=false;
  const auto starts=scanner()->starts;
  testNow=lastScanAt;
  loop();
  CHECK(scanner()->starts==starts+1 && !scanning && doScan);
  scanner()->startOk=true;
  testNow=lastScanAt;
  loop();
  CHECK(scanner()->starts==starts+2 && scanning && !doScan);
}


// ---------- plug and play: remembered trainer, BOOT button, settings ----------

static void rememberedTrainerIgnoresCloserOnes() {
  // retriesScanWhenScanStartFails left a scan running with no trainer connected.
  CHECK(scanning && !realConnected);
  NimBLEAdvertisedDevice closer; closer.name="Closer trainer"; closer.rssi=-20;
  closer.address=NimBLEAddress("33:33:33:33:33:33");
  advertise(closer);
  CHECK(!doConnectReal && !haveCandidate);
  advertise(trainer); // The remembered MAC connects at once, no need to finish the scan.
  CHECK(doConnectReal);
  loop();
  CHECK(realConnected);
  settleControlOnConnect();
}

static void wheelControlPointsSetWheelRevolutions() {
  subscribeBothClients(); clearDeliveries();
  auto* cps=virtualCpsControlPointChr; auto* csc=virtualCscControlPointChr;
  CHECK(cps && cps->callbacks && csc && csc->callbacks);
  const auto trainerWrites=realControlPointChr->writes.size();
  // Every answer goes to the sender only.
  auto answer=[&](NimBLECharacteristic* cp,const Bytes& request) {
    cp->indications.clear();
    cp->setValue(request.data(),request.size());
    NimBLEConnInfo info(GARMIN);
    cp->callbacks->onWrite(cp,info);
    if(cp->indications.empty()) return Bytes{};
    CHECK(cp->indications.size()==1 && cp->indications[0].handle==GARMIN);
    return cp->indications[0].bytes;
  };
  auto cpsRevs=[] { notifyBoth(100); return readU32(virtualCpsMeasurementChr->notifications.back().bytes.data(),4); };
  auto cscRevs=[] { return readU32(virtualCscMeasurementChr->notifications.back().bytes.data(),1); };

  virtualSpeedModel.reset();
  virtualSpeedModel.update(200,1000,true,1800,true,100);
  const uint32_t revs=virtualSpeedModel.getCumulativeRevs();
  CHECK(revs==47 && cpsRevs()==revs);

  CHECK(answer(cps,{0x01,0x78,0x56,0x34,0x12})==Bytes({0x20,0x01,0x01}));
  CHECK(cpsRevs()==0x12345678 && cscRevs()==0x12345678); // one count for both services
  virtualSpeedModel.update(200,1250,true,1800,true,101); // one more revolution
  CHECK(cpsRevs()==0x12345679 && cscRevs()==0x12345679);

  CHECK(answer(cps,{0x01,0,0,0,0})==Bytes({0x20,0x01,0x01})); // below the raw count: wraps
  CHECK(cpsRevs()==0);
  CHECK(answer(csc,{0x01,5,0,0,0})==Bytes({0x10,0x01,0x01})); // same request over CSC
  CHECK(cpsRevs()==5 && cscRevs()==5);

  CHECK(answer(cps,{0x01,1,0})==Bytes({0x20,0x01,0x03}));       // truncated
  CHECK(answer(cps,{0x01,1,0,0,0,0})==Bytes({0x20,0x01,0x03})); // too long
  CHECK(answer(cps,{0x0C})==Bytes({0x20,0x0C,0x02}));           // not supported
  CHECK(answer(cps,{}).empty());
  CHECK(answer(csc,{0x03})==Bytes({0x10,0x03,0x02}));
  CHECK(cpsRevs()==5); // rejected requests change nothing
  CHECK(realControlPointChr->writes.size()==trainerWrites && commandQueue.isEmpty());

  wheelRevOffset=0; clearDeliveries();
}

#if BOARD_HAS_RGB_STATUS_LED
static bool rgbIs(RgbColor c) { return testRgb.r==c.r && testRgb.g==c.g && testRgb.b==c.b; }

static void rgbLedShowsConnectionState() {
  using Led=RgbStatusLed;
  CHECK(Led::pick(false,false,false,0,0)==Led::BLUE_DIM && Led::pick(false,false,false,0,Led::BLINK_MS)==Led::OFF);
  CHECK(Led::pick(false,false,true,0,Led::BLINK_MS)==Led::BLUE);
  CHECK(Led::pick(true,true,false,1,0)==Led::MAGENTA);
  // Through the real loop(), with the trainer connected.
  CHECK(realConnected);
  const int clients=proxyServer->connectedCount;
  proxyServer->connectedCount=0; loop(); CHECK(rgbIs(Led::YELLOW));
  proxyServer->connectedCount=1; loop(); CHECK(rgbIs(Led::GREEN));
  const auto writes=testRgb.writes; loop(); CHECK(testRgb.writes==writes); // only on change
  proxyServer->connectedCount=clients; loop();
}
#endif

// ---------- sleep ----------

// 0.5 rpm units and watts, as a trainer sends them at ~4 Hz (here: once a second).
static void trainerSends(uint8_t cadence05,uint8_t watts) {
  uint8_t d[]={0x44,0, 0,0, cadence05,0, watts,0};
  realIndoorBikeDataCallback(nullptr,d,sizeof(d),true);
}
// The trainer keeps streaming, but nobody pedals.
static void idleFor(unsigned long ms) {
  for(const auto end=testNow+ms; testNow<end; testNow+=1000) { if(realConnected) trainerSends(0,0); loop(); }
}
static void waitForSleepScan(uint32_t duration=SLEEP_SCAN_MS) {
  CHECK(doScan && !scanning);
  const auto starts=scanner()->starts;
  testNow=lastScanAt-2; loop(); CHECK(scanner()->starts==starts);
  testNow=lastScanAt; loop(); CHECK(scanner()->starts==starts+1 && scanner()->duration==duration);
}
static bool advertisingStarted() { return NimBLEDevice::advertising.active; }

static void sleepIsOffByDefault() {
  CHECK(settings.get().sleepMin==0 && !settings.isSaved("sleep_min"));
  trainerSends(120,80); loop();
  idleFor(SLEEP_MIN_MAX*60000UL+60000);
  CHECK(!asleep && realConnected);
}

static void sleepSettingIsValidatedAndRestartsTheIdleTime() {
  for(auto* bad:{"set sleep_min -1","set sleep_min 241","set sleep_min 2.5","set sleep_min on"}) executeSerialCommand(bad);
  CHECK(settings.get().sleepMin==0 && !settings.isSaved("sleep_min"));
  executeSerialCommand("set sleep_min 10"); // Hours after the last pedalling: must not sleep at once.
  CHECK(settings.get().sleepMin==10 && settings.isSaved("sleep_min"));
  SettingsStore afterReboot; afterReboot.load(); CHECK(afterReboot.get().sleepMin==10);
  loop(); CHECK(!asleep);
}

static void sleepsOnlyAfterTheWholeIdleTime() {
  proxyServer->connectedCount=2;
  trainerSends(120,80); loop();
  idleFor(595000); CHECK(!asleep && realConnected);
  trainerSends(0,80); loop();   // Power alone counts as pedalling...
  idleFor(595000); CHECK(!asleep);
  trainerSends(120,0); loop();  // ...and so does cadence alone.
  idleFor(595000); CHECK(!asleep && proxyServer->connectedCount==2);
  writeCp({FTMS_CP_OP_SET_TARGET_POWER,200,0}); processQueuedCommands(); reply(FTMS_CP_OP_SET_TARGET_POWER);
  CHECK(hasLastControl);
  idleFor(6000);
  CHECK(asleep && !realConnected && proxyServer->connectedCount==0 && !advertisingStarted());
  CHECK(!hasLastControl); // The next ride starts without this target.
  loop(); CHECK(statusLed.getState()==LedState::OFF);
#if BOARD_HAS_RGB_STATUS_LED
  // Asleep: a short flash every few seconds, dark in between.
  using Led=RgbStatusLed;
  CHECK(Led::pickAsleep(false,false,0)==Led::BLUE_DIM && Led::pickAsleep(false,false,Led::SLEEP_FLASH_MS)==Led::OFF);
  CHECK(Led::pickAsleep(false,false,Led::SLEEP_PERIOD_MS)==Led::BLUE_DIM && Led::pickAsleep(false,true,0)==Led::OFF);
  CHECK(rgbIs(Led::pickAsleep(false,false,testNow-1)));
#endif
}

static void sleepProbesNeverAdvertise() {
  const auto restarts=restartCalls;
  waitForSleepScan(); completeScan(); // Trainer off: pause, then scan again.
  CHECK(asleep && lastScanAt==testNow+SLEEP_SCAN_GAP_MS);

  for(int probe=0;probe<3;++probe) { // Trainer on, nobody pedalling.
    waitForSleepScan(); advertise(trainer); loop();
    CHECK(realConnected && proxyReady && asleep);
    for(const auto end=testNow+SLEEP_PROBE_MS-500; testNow<end; testNow+=250) {
      trainerSends(0,0); loop();
      CHECK(realConnected && !advertisingStarted());
      CHECK(statusLed.getState()==LedState::OFF);
    }
    executeSerialCommand("adv"); CHECK(!advertisingStarted()); // not even by hand
    testNow+=500; loop();
    CHECK(asleep && !realConnected && !advertisingStarted());
    CHECK(lastScanAt>testNow+SLEEP_PROBE_GAP_MS-10);
  }

  // A client that slipped in is disconnected.
  proxyServer->connectedCount=1; testNow+=1000; loop(); CHECK(proxyServer->connectedCount==0);

  // A failed connection keeps the slow pace too.
  waitForSleepScan(); realClient->connectOk=false; advertise(trainer); loop();
  CHECK(!realConnected && asleep && lastScanAt>testNow+SLEEP_PROBE_GAP_MS-10);
  CHECK(restartCalls==restarts);
}

static void pedallingWakesTheBridge() {
  waitForSleepScan(); advertise(trainer); loop();
  CHECK(realConnected && asleep && !advertisingStarted());
  trainerSends(120,80); testNow+=500; loop();
  CHECK(!asleep && realConnected && advertisingStarted());
  settleControlOnConnect(); // Only Request Control: no old target.
  testNow+=SLEEP_PROBE_MS; trainerSends(0,0); loop(); CHECK(realConnected); // No longer a probe.
}

static void buttonAndSettingsWakeTheBridge() {
  idleFor(601000); CHECK(asleep);
  bootButtonLevel=LOW; loop(); bootButtonLevel=HIGH; loop(); CHECK(asleep); // contact noise
  bootButtonLevel=LOW; loop(); testNow+=SLEEP_WAKE_PRESS_MS; loop(); bootButtonLevel=HIGH;
  CHECK(!asleep && scanning && scanner()->duration==8000);
  CHECK(settings.get().trainerMac[0]!=0); // A short press does not forget the trainer.

  completeScan(); testNow+=600000; loop(); CHECK(asleep); // Trainer never found: sleeps as well.
  executeSerialCommand("set sleep_min 0"); CHECK(!asleep);
  loop(); CHECK(scanning);
  advertise(trainer); loop(); CHECK(realConnected);
  settleControlOnConnect();
  executeSerialCommand("set sleep_min"); CHECK(!settings.isSaved("sleep_min"));
  proxyServer->connectedCount=1; subscribeBothClients(); clearDeliveries();
}

static void asleepWithoutKnownTrainerScansInFull() {
  const std::string mac=targetMac;
  disconnectTrainer(); targetMac[0]=0; asleep=true;
  lastScanAt=testNow+10;
  waitForSleepScan(8000); // The closest trainer can only be chosen after a full scan.
  asleep=false; std::strcpy(targetMac,mac.c_str());
  advertise(trainer); loop(); CHECK(realConnected);
  settleControlOnConnect();
}

static void bootButtonForgetsTrainerAndPicksAgain() {
  const auto disconnects=realClient->disconnectCalls;
  bootButtonLevel=LOW;
  const auto pressedAt=testNow; loop(); // loop() itself advances the clock by 1 ms (delay).
  testNow=pressedAt+BOOT_BUTTON_HOLD_MS-1; loop();
  CHECK(settings.get().trainerMac[0]!=0 && realClient->disconnectCalls==disconnects);
  testNow=pressedAt+BOOT_BUTTON_HOLD_MS; loop();
  CHECK(settings.get().trainerMac[0]==0 && targetMac[0]==0);
  CHECK(!Preferences::store["trainerbridge"].count("trainer_mac"));
  loop(); CHECK(statusLed.getState()==LedState::CONFIRM || !ENABLE_STATUS_LED); // fast blink
#if BOARD_HAS_RGB_STATUS_LED
  CHECK(rgbIs(RgbStatusLed::MAGENTA));
#endif
  CHECK(!realConnected && doScan); // The link was dropped to search again.
  testNow+=5000; loop(); CHECK(scanning); // Still held: fires only once.
#if BOARD_HAS_RGB_STATUS_LED
  CHECK(!rgbIs(RgbStatusLed::MAGENTA));
#endif
  bootButtonLevel=HIGH; loop();

  NimBLEAdvertisedDevice other; other.name="Other trainer"; other.rssi=-70;
  other.address=NimBLEAddress("44:44:44:44:44:44");
  advertise(other); advertise(trainer);
  completeScan();
  CHECK(doConnectReal && realTrainerAddress.toString()==trainer.address.toString());
  loop();
  CHECK(realConnected && std::string(settings.get().trainerMac)==trainer.address.toString());
  settleControlOnConnect();
}

static void serialSetSavesValidatesAndApplies() {
  executeSerialCommand("SET power_scale 1.10");
  CHECK(std::fabs(powerFilter.getScale()-1.10f)<0.001f);
  CHECK(std::get<float>(Preferences::store["trainerbridge"]["power_scale"])>1.09f);

  executeSerialCommand("set mass_kg 9999"); // Out of range: rejected, nothing saved.
  CHECK(settings.get().massKg==VIRTUAL_TOTAL_MASS_KG && !settings.isSaved("mass_kg"));
  executeSerialCommand("set bogus 1");
  CHECK(!settings.isSaved("bogus"));

  executeSerialCommand("set wheel_mm 2105");
  CHECK(std::fabs(VirtualSpeedModel::wheelCircumferenceM()-2.105f)<0.0001f);

  executeSerialCommand("set name Antonio Bike"); // Case kept; applies after a reboot.
  CHECK(std::string(settings.get().deviceName)=="Antonio Bike");
  CHECK(std::string(deviceName)=="TrainerBridge-A1B2");

  executeSerialCommand("set speed_source trainer");
  CHECK(settings.get().trainerSpeed && cfgTrainerSpeed);
  executeSerialCommand("set speed_source auto");
  CHECK(settings.get().trainerSpeed && cfgTrainerSpeed);

  executeSerialCommand("set speed_sensor off");
  CHECK(!settings.get().speedSensor && cfgSpeedSensor);
  executeSerialCommand("set speed_sensor maybe");
  CHECK(!settings.get().speedSensor);

  executeSerialCommand("set trainer_mac AA:BB:CC:DD:EE:0X"); // Invalid MAC: kept as is.
  CHECK(std::string(settings.get().trainerMac)==trainer.address.toString());
  executeSerialCommand("set trainer_mac AA:BB:CC:DD:EE:FF"); // Same trainer, now pinned.
  CHECK(settings.get().trainerPinned && std::string(targetMac)==trainer.address.toString());
  testNow=lastScanAt; loop(); advertise(trainer); loop(); CHECK(realConnected);
  settleControlOnConnect();

  // Pinning another trainer by name drops the current link and matches by name.
  executeSerialCommand("set trainer_mac");
  executeSerialCommand("set trainer_name Rysel");
  CHECK(std::string(targetName)=="Rysel" && targetMac[0]==0 && !realConnected);
  NimBLEAdvertisedDevice other; other.name="Other trainer"; other.address=NimBLEAddress("55:55:55:55:55:55");
  testNow=lastScanAt; loop(); CHECK(scanning);
  advertise(other); CHECK(!doConnectReal && !haveCandidate);
  advertise(trainer); CHECK(doConnectReal); loop(); CHECK(realConnected);
  settleControlOnConnect();
  CHECK(std::string(settings.get().trainerMac).empty()); // A name match is not "learned".
}

static void settingsSurviveRebootAndResetErasesThem() {
  SettingsStore afterReboot; afterReboot.load();
  CHECK(std::fabs(afterReboot.get().powerScale-1.10f)<0.001f);
  CHECK(afterReboot.get().wheelMm==2105 && !afterReboot.get().speedSensor && afterReboot.get().trainerSpeed);
  CHECK(std::string(afterReboot.get().deviceName)=="Antonio Bike");
  CHECK(std::string(afterReboot.get().trainerName)=="Rysel");

  const auto restarts=restartCalls;
  executeSerialCommand("reset");
  CHECK(restartCalls==restarts+1 && Preferences::store["trainerbridge"].empty());
  SettingsStore fresh; fresh.load();
  CHECK(fresh.get().powerScale==DEFAULT_POWER_SCALE && fresh.get().trainerName[0]==0 && !fresh.get().trainerSpeed);
}

static void queueCoalescesPerClient() {
  CommandQueue queue;
  uint8_t command[]={FTMS_CP_OP_SET_TARGET_POWER,1,0};
  CHECK(queue.push(command,3,command[0],1,APP));
  command[1]=2; CHECK(queue.push(command,3,command[0],2,APP));
  command[1]=3; CHECK(queue.push(command,3,command[0],3,GARMIN));
  QueuedCommand out{};
  CHECK(queue.count()==2 && queue.pop(out));
  CHECK(out.targetValue==2 && out.connHandle==APP);
  CHECK(queue.pop(out) && out.targetValue==3 && out.connHandle==GARMIN);
}

static void queueEnforcesBoundsAndCapacity() {
  CommandQueue queue;
  uint8_t command[]={FTMS_CP_OP_STOP_PAUSE,1};
  CHECK(!queue.push(nullptr,2,command[0]));
  CHECK(!queue.push(command,21,command[0]));
  for(size_t i=0;i<CommandQueue::CAPACITY;++i) CHECK(queue.push(command,2,command[0]));
  CHECK(queue.isFull() && !queue.push(command,2,command[0]));
  QueuedCommand out{};
  queue.clear(); CHECK(queue.isEmpty() && !queue.pop(out));
}

int main() {
  const std::vector<std::pair<const char*,void(*)()>> tests={
#define T(fn) {#fn,fn}
    T(moduleSelfChecks),
    T(bootStartsAnEightSecondScan),
    T(bootConfiguresBoardPins),
    T(bootUsesUniqueNameAndBridgeMarker),
    T(ignoresOtherDevicesAndRetriesAfterThreeSeconds),
    T(picksClosestTrainerAndRemembersIt),
    T(requestsTrainerControlOnConnect),
    T(forwardsAppRequestUntilTrainerGrantsControl),
    T(pausesAdvertisingAtTwoClients),
    T(sendsIdenticalTelemetryToEverySubscriber),
    T(deliversNotificationsOnlyToSubscribedClients),
    T(forwardsCadenceWhenPresent),
    T(forwardsTrainerSpeedAndDistanceWhenPresent),
    T(keepsWheelCountersMonotonicAcrossTrainerResetsAndSubRevSteps),
    T(fallsBackToVirtualWhenTrainerSpeedIsZeroOrAbsent),
    T(omitsCrankFieldsWhenCadenceDisappears),
    T(relaysCrankWithoutVirtualWheel),
    T(skipsCrankRevolutionsDuringTelemetryGaps),
    T(staleWatchdogZeroesPowerWithoutStoppingStatus),
    T(rejectsTruncatedTelemetry),
    T(answersControlAndResetLocally),
    T(startIsAnsweredLocallyAndForwardedToTrainer),
    T(rejectsEmptyAndOversizedWrites),
    T(forwardsErgTargetAndRoutesResponseToSender),
    T(protectsActiveErgOwnerFromOtherClientCommands),
    T(lastClientToSetTargetPowerOwnsErg),
    T(retriesControlCommandOnWriteFailAndTimeout),
    T(reacquiresControlOnControlNotPermittedAndRetries),
    T(forwardsSimulationParameters),
    T(handlesResponseArrivingBeforeWriteReturns),
    T(forwardsTrainerFailureWithoutStatusChange),
    T(failsWhenTrainerWriteFails),
    T(timesOutAndDropsLateResponse),
    T(departedAppGetsNoResponseAndOthersGetNoBroadcast),
    T(survivesTwentyTrainerReconnects),
    T(restoresLastTargetAfterTrainerReconnect),
    T(silentTrainerIsReconnectedThenBridgeRestarts),
    T(unansweredWriteRebuildsTrainerLink),
    T(rejectedWriteResponseIsRetried),
    T(failedConnectOrSubscribeReturnsToScanning),
    T(retriesScanWhenScanStartFails),
    T(rememberedTrainerIgnoresCloserOnes),
    T(wheelControlPointsSetWheelRevolutions),
#if BOARD_HAS_RGB_STATUS_LED
    T(rgbLedShowsConnectionState),
#endif
    T(sleepIsOffByDefault),
    T(sleepSettingIsValidatedAndRestartsTheIdleTime),
    T(sleepsOnlyAfterTheWholeIdleTime),
    T(sleepProbesNeverAdvertise),
    T(pedallingWakesTheBridge),
    T(buttonAndSettingsWakeTheBridge),
    T(asleepWithoutKnownTrainerScansInFull),
    T(bootButtonForgetsTrainerAndPicksAgain),
    T(serialSetSavesValidatesAndApplies),
    T(settingsSurviveRebootAndResetErasesThem),
    T(queueCoalescesPerClient),
    T(queueEnforcesBoundsAndCapacity),
#undef T
  };
  for(const auto& [name,fn]:tests) {
    currentTest=name;
    fn();
    std::printf("ok   %s\n",name);
  }
  std::printf("PASS: %zu tests\n",tests.size());
}
