// Shared TOML field readers for the manifest loaders (module.toml, plugin.toml).
//
// Each reader type-checks one key and produces a precise error message
// naming the manifest and the key on failure.

#pragma once

#include <toml.hpp>

#include <filesystem>
#include <string>
#include <vector>

namespace engine
{

namespace manifest_readers
{

// Sanity bound on one string-array field. The largest legitimate list today
// is the planet module's config_keys (one entry per recognized key); the
// 1 MiB manifest cap bounds the real size, this just rejects runaway arrays.
inline constexpr std::size_t maximumArrayEntries = 512u;

inline std::string describeLocation(const char *manifestLabel, const std::filesystem::path &manifestPath)
{
    return std::string(manifestLabel) + " '" + manifestPath.string() + "'";
}

// Required key: missing or wrong type fails.
inline bool readRequiredString(const toml::table &table, const std::string &key, std::string &out,
    const char *manifestLabel, const std::filesystem::path &manifestPath, std::string &errorMessage)
{
    const toml::node *value = table.get(key);
    if (value == nullptr)
    {
        errorMessage = describeLocation(manifestLabel, manifestPath) + " is missing the required key '" + key + "'";
        return false;
    }
    const auto *stringValue = value->as_string();
    if (stringValue == nullptr)
    {
        errorMessage = describeLocation(manifestLabel, manifestPath) + " key '" + key + "' must be a string";
        return false;
    }
    out = stringValue->get();
    if (out.size() > 4096u)
    {
        errorMessage = describeLocation(manifestLabel, manifestPath) + " key '" + key + "' exceeds 4096 bytes";
        return false;
    }
    return true;
}

// Optional key: absent is fine, wrong type fails.
inline bool readOptionalString(const toml::table &table, const std::string &key, std::string &out,
    const char *manifestLabel, const std::filesystem::path &manifestPath, std::string &errorMessage)
{
    const toml::node *value = table.get(key);
    if (value == nullptr)
    {
        return true;
    }
    const auto *stringValue = value->as_string();
    if (stringValue == nullptr)
    {
        errorMessage = describeLocation(manifestLabel, manifestPath) + " key '" + key + "' must be a string";
        return false;
    }
    out = stringValue->get();
    if (out.size() > 4096u)
    {
        errorMessage = describeLocation(manifestLabel, manifestPath) + " key '" + key + "' exceeds 4096 bytes";
        return false;
    }
    return true;
}

// Optional array-of-strings key; wrong type or element type fails.
inline bool readStringArray(const toml::table &table, const std::string &key, std::vector<std::string> &out,
    const char *manifestLabel, const std::filesystem::path &manifestPath, std::string &errorMessage)
{
    const toml::node *value = table.get(key);
    if (value == nullptr)
    {
        return true;
    }
    const auto *arrayValue = value->as_array();
    if (arrayValue == nullptr)
    {
        errorMessage = describeLocation(manifestLabel, manifestPath) + " key '" + key + "' must be an array of strings";
        return false;
    }
    if (arrayValue->size() > maximumArrayEntries)
    {
        errorMessage = describeLocation(manifestLabel, manifestPath) + " key '" + key + "' exceeds "
                     + std::to_string(maximumArrayEntries) + " entries";
        return false;
    }
    for (const toml::node &element : *arrayValue)
    {
        const auto *elementString = element.as_string();
        if (elementString == nullptr)
        {
            errorMessage
                = describeLocation(manifestLabel, manifestPath) + " key '" + key + "' must contain only strings";
            return false;
        }
        const std::string item = elementString->get();
        if (item.empty() || item.size() > 4096u)
        {
            errorMessage = describeLocation(manifestLabel, manifestPath)
                         + " key '" + key + "' contains an empty or oversized string";
            return false;
        }
        out.push_back(item);
    }
    return true;
}

} // namespace manifest_readers

} // namespace engine

