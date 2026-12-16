#pragma once

#include "Arduino.h"
#include <map>
#include <string>

class Preferences
{
public:
    static std::map<std::string, std::string> &string_store()
    {
        static std::map<std::string, std::string> store;
        return store;
    }

    static std::map<std::string, bool> &bool_store()
    {
        static std::map<std::string, bool> store;
        return store;
    }

    static void clear_all()
    {
        string_store().clear();
        bool_store().clear();
    }

    static void set_raw(const char *key, const char *value)
    {
        string_store()[key] = value;
    }

    bool begin(const char *, bool = false) { return true; }

    bool getBool(const char *key, bool defaultValue = false)
    {
        auto it = bool_store().find(key);
        return it == bool_store().end() ? defaultValue : it->second;
    }

    size_t putBool(const char *key, bool value)
    {
        bool_store()[key] = value;
        return 1;
    }

    String getString(const char *key, const char *defaultValue = "")
    {
        auto it = string_store().find(key);
        return it == string_store().end() ? String(defaultValue) : String(it->second);
    }

    size_t putString(const char *key, const char *value)
    {
        string_store()[key] = value ? value : "";
        return value ? std::strlen(value) : 0;
    }
};
