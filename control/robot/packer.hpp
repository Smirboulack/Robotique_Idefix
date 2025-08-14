#pragma once 
#include <any>
#include <encoding/pack.h>
#include <string.h>

template <typename T>
encoding::List encodeList(const std::vector<T>& list){
  encoding::List l;
  l.insert(l.end(), list.begin(), list.end());
  return l;
}

template <typename T>
std::vector<T> decodeList(const encoding::List& list){
  std::vector<T> vec;
  vec.reserve(list.size());
  for (int i = 0; i < list.size(); i++)
    vec.push_back(std::any_cast<T>(list[i]));
  return vec;
}

template <typename K>
encoding::Bytearray pack_struct(const encoding::Generic b) {
  encoding::Bytearray ba;
  auto* bytes = reinterpret_cast<const unsigned char *>(&b.value<K>());
  for (int i = 0; i < sizeof(K); i++) {
    ba.push_back(bytes[i]);
  }
  return ba;
}

template <typename K>
encoding::DecoderResult unpack_struct(const encoding::Bytearray &buffer,
                                      int index) {
  char ba[sizeof(K)];
  memcpy(ba, buffer.data() + index, sizeof(K));
  // const K* ba = reinterpret_cast<const K*>(buffer.data() + index);
  return encoding::DecoderResult(index + sizeof(K), reinterpret_cast<K*>(ba)[0]);
}

#define Register_Type(Type, Id)\
template <>                                                                  \
struct encoding::PackTraits<Type> : encoding::RegisteredInFactory<Type> {          \
  static std::string code() { return Id; }                                   \
  static encoding::Bytearray encode(const encoding::Generic &b) {            \
    return pack_struct<Type>(b);                                                \
  }\
  static encoding::DecoderResult decode(const encoding::Bytearray &buffer,\
                                        int index) {\
    return unpack_struct<Type>(buffer, index);\
  }\
private:\
  static void fake() { s_bRegistered; }\
}\

