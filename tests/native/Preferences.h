#pragma once
#include <stdint.h>
#include <stddef.h>
#include <map>
#include <string>

// Shared in-memory fixture for the Preferences API used by Gray8.
inline std::map<std::string, std::map<std::string, uint32_t>>& mockNvs() {
    static std::map<std::string, std::map<std::string, uint32_t>> values;
    return values;
}

class Preferences {
public:
    bool begin(const char* name, bool readOnly = false) {
        name_ = name;
        read_only_ = readOnly;
        if (readOnly) return mockNvs().count(name_) != 0;
        mockNvs()[name_];
        return true;
    }
    void end() {}
    uint16_t getUShort(const char* key, uint16_t fallback = 0) { return get(key, fallback); }
    uint8_t getUChar(const char* key, uint8_t fallback = 0) { return get(key, fallback); }
    bool getBool(const char* key, bool fallback = false) { return get(key, fallback) != 0; }
    size_t putUShort(const char* key, uint16_t value) { return put(key, value, 2); }
    size_t putUChar(const char* key, uint8_t value) { return put(key, value, 1); }
    size_t putBool(const char* key, bool value) { return put(key, value, 1); }
private:
    uint32_t get(const char* key, uint32_t fallback) {
        const auto& values = mockNvs()[name_];
        const auto found = values.find(key);
        return found == values.end() ? fallback : found->second;
    }
    size_t put(const char* key, uint32_t value, size_t size) {
        if (read_only_) return 0;
        mockNvs()[name_][key] = value;
        return size;
    }
    std::string name_;
    bool read_only_ = false;
};
