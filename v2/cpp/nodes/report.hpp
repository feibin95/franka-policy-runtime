#pragma once
#include <json-c/json.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

namespace vla {
class Json {
public:
  Json(const char *text) : Json(json_object_new_string(text)) {}
  Json(const std::string &text) : Json(text.c_str()) {}
  Json(double value) : Json(json_object_new_double(value)) {}
  Json(int value) : Json(json_object_new_int(value)) {}
  Json(int64_t value) : Json(json_object_new_int64(value)) {}
  Json(bool value) : Json(json_object_new_boolean(value)) {}
  static Json object() { return Json(json_object_new_object()); }
  static Json array() { return Json(json_object_new_array()); }
  template <class Range> static Json numbers(const Range &values) {
    Json result = array();
    for (const auto value : values)
      result.append(Json(double(value)));
    return result;
  }
  void set(const char *key, const Json &value) {
    json_object_object_add(ptr_.get(), key, json_object_get(value.ptr_.get()));
  }
  void set_null(const char *key) {
    json_object_object_add(ptr_.get(), key, nullptr);
  }
  void append(const Json &value) {
    json_object_array_add(ptr_.get(), json_object_get(value.ptr_.get()));
  }
  void save(const std::string &path) const {
    if (json_object_to_file_ext(path.c_str(), ptr_.get(),
                                JSON_C_TO_STRING_PRETTY) < 0)
      throw std::runtime_error("cannot write report " + path);
  }

private:
  explicit Json(json_object *value) : ptr_(value, &json_object_put) {
    if (!value)
      throw std::bad_alloc();
  }
  std::shared_ptr<json_object> ptr_;
};
} // namespace vla
