#include "runtime.hpp"
#include "runtime_expected.hpp"
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mujoco/mujoco.h>
#include <openssl/evp.h>
#include <sstream>
#include <stdexcept>
std::string verify_mujoco_runtime() {
  if (mj_version() != mjVERSION_HEADER)
    throw std::runtime_error("MuJoCo header/runtime ABI mismatch");
  Dl_info info{};
  if (!dladdr(reinterpret_cast<void *>(mj_version), &info) || !info.dli_fname)
    throw std::runtime_error("cannot resolve loaded MuJoCo");
  auto path = std::filesystem::canonical(info.dli_fname).string();
  std::ifstream f(path, std::ios::binary);
  if (!f)
    throw std::runtime_error("cannot read loaded MuJoCo");
  EVP_MD_CTX *ctx = EVP_MD_CTX_new();
  if (!ctx)
    throw std::runtime_error("digest allocation");
  EVP_DigestInit_ex(ctx, EVP_sha256(), nullptr);
  char buffer[65536];
  while (f) {
    f.read(buffer, sizeof buffer);
    EVP_DigestUpdate(ctx, buffer, f.gcount());
  }
  unsigned char hash[EVP_MAX_MD_SIZE];
  unsigned n = 0;
  EVP_DigestFinal_ex(ctx, hash, &n);
  EVP_MD_CTX_free(ctx);
  std::ostringstream h;
  for (unsigned i = 0; i < n; i++)
    h << std::hex << std::setw(2) << std::setfill('0') << unsigned(hash[i]);
  if (path != EXPECTED_MJ_PATH || h.str() != EXPECTED_MJ_SHA)
    throw std::runtime_error("unauthorized loaded MuJoCo: " + path +
                             " SHA256 " + h.str());
  return "{\"path\":\"" + path + "\",\"sha256\":\"" + h.str() +
         "\",\"build_id\":\"" + EXPECTED_MJ_BUILD_ID +
         "\",\"header\":" + std::to_string(mjVERSION_HEADER) +
         ",\"runtime\":" + std::to_string(mj_version()) + "}";
}
