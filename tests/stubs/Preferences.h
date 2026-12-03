#pragma once
// NVS double: one process-wide key/value store per namespace, like flash survives a reboot.
#include <map>
#include <string>
#include <variant>
#include <cstring>
#include <cstdio>
#include <cstdint>
#include <cmath>
class Preferences {
public:
  using Value = std::variant<std::string, float, uint16_t, bool>;
  inline static std::map<std::string, std::map<std::string, Value>> store;
  inline static unsigned writes = 0;
  bool begin(const char* ns, bool readOnly=false) {
    if (readOnly && !store.count(ns)) return false;
    _ns = ns; _ro = readOnly; store[_ns]; return true;
  }
  void end() {}
  bool isKey(const char* k) { return store[_ns].count(k) > 0; }
  bool remove(const char* k) { if(_ro) return false; ++writes; return store[_ns].erase(k) > 0; }
  bool clear() { if(_ro) return false; ++writes; store[_ns].clear(); return true; }
  size_t putString(const char* k, const char* v) { if(_ro) return 0; ++writes; store[_ns][k]=std::string(v); return std::strlen(v); }
  size_t putFloat(const char* k, float v) { if(_ro) return 0; ++writes; store[_ns][k]=v; return 4; }
  size_t putUShort(const char* k, uint16_t v) { if(_ro) return 0; ++writes; store[_ns][k]=v; return 2; }
  size_t putBool(const char* k, bool v) { if(_ro) return 0; ++writes; store[_ns][k]=v; return 1; }
  size_t getString(const char* k, char* out, size_t max) {
    auto* v = find<std::string>(k); if(!v) return 0;
    std::snprintf(out, max, "%s", v->c_str()); return v->size() + 1;
  }
  float getFloat(const char* k, float d = NAN) { auto* v = find<float>(k); return v ? *v : d; }
  uint16_t getUShort(const char* k, uint16_t d = 0) { auto* v = find<uint16_t>(k); return v ? *v : d; }
  bool getBool(const char* k, bool d = false) { auto* v = find<bool>(k); return v ? *v : d; }
private:
  template<class T> T* find(const char* k) {
    auto it = store[_ns].find(k); if(it == store[_ns].end()) return nullptr;
    return std::get_if<T>(&it->second);
  }
  std::string _ns; bool _ro = false;
};
