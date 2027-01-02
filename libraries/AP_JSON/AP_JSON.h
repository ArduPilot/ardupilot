/*
  ArduPilot JSON parser
 */

#pragma once

#include <cstdio>
#include <AP_Common/AP_Common.h>
#include <map>
#include <string>
#include <vector>

class AP_JSON
{
public:
    struct null {};

    class value
    {
    public:
        typedef std::vector<value> array;
        typedef std::map<std::string, value> object;
        union _storage {
            bool boolean_;
            double number_;
            std::string *string_;
            array *array_;
            object *object_;
        };


    protected:
        int type_;
        _storage u_;

    public:
        value();
        value(int type, bool);
        explicit value(bool b);
        explicit value(double n);
        explicit value(const std::string &s);
        explicit value(const array &a);
        explicit value(const object &o);
        explicit value(std::string &&s);
        explicit value(array &&a);
        explicit value(object &&o);

        explicit value(const char *s);
        value(const char *s, size_t len);
        ~value();
        value(const value &x);
        value &operator=(const value &x);
        // noexcept so a growing array moves its values instead of
        // deep copying them
        value(value &&x) noexcept;
        value &operator=(value &&x) noexcept;
        void swap(value &x) noexcept;
        template <typename T> bool is() const WARN_IF_UNUSED;
        template <typename T> const T &get() const;
        template <typename T> T &get();
        template <typename T> void set(const T &);
        template <typename T> void set(T &&);
        bool evaluate_as_boolean() const WARN_IF_UNUSED;
        const value &get(const size_t idx) const;
        const value &get(const std::string &key) const;

        bool contains(const size_t idx) const WARN_IF_UNUSED;
        bool contains(const std::string &key) const WARN_IF_UNUSED;
        std::string to_str() const;

    private:
        template <typename T> value(const T *); // intentionally defined to block implicit conversion of pointer to bool
        void clear();
    };

    static std::string parse(value &out, const std::string &s);

    // load a json file, returning a value object.
    // caller must delete the returned pointer when done.
    static value *load_json(const char *filename);
};

