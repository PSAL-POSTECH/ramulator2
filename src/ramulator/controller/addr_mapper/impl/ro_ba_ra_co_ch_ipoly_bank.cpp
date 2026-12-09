#include <cstdio>
#include <cstdlib>

#include "ramulator/controller/addr_mapper/i_addr_mapper.h"
#include "ramulator/controller/addr_mapper/addr_mapper_base.h"

namespace Ramulator {

// RoBaRaCoCh with an IPOLY bank hash (FlashGPU-Sim GPU yaml only; the NDP-side yaml keeps RoBaRaCoCh).
//
// The row/bank/column layout is exactly RoBaRaCoCh's (the same slicing as ro_ba_ra_co_ch.cpp, which is
// left untouched); afterwards the bank index is replaced by ipoly16(row, bank), the 16-bank IPOLY(5)
// set-index function of GPGPU-Sim (src/gpgpu-sim/hashing.cc ipoly_hash_function, bank_set_num 16),
// i.e. what GPGPU-Sim's own DRAM model does with -dram_bnk_indexing_policy 2 (dram.cc IPOLY_BK_INDEX:
// bk = ipoly_hash_function(tlx.row, tlx.bk, nbk)). For a fixed row the hash is a bijection on the 16 banks,
// so it only changes which bank a row's data lands in; arrays 2^n rows apart no longer share a bank.
//
// The hashed index covers every bank bit: BankGroup (if the standard has that level) above Bank.
// Only a 16-bank total is supported (the hashing.cc equation set used here).
//
// RAMULATOR_ADDR_MAPPER_TRACE=N prints the first N mappings (all instances together) to stderr.
class RoBaRaCoChIpolyBank : public IAddrMapper, public AddrMapperBase {
  RAMULATOR_REGISTER_IMPLEMENTATION_DERIVED(IAddrMapper, RoBaRaCoChIpolyBank, AddrMapperBase,
                                            "RoBaRaCoChIpolyBank")
  int m_bank_lvl = -1;    // addr_vec index of Bank
  int m_bg_lvl = -1;      // addr_vec index of BankGroup, -1 if the standard has none
  int m_bank_bits = 0;    // bits of Bank
  int m_row_lvl = -1;     // addr_vec index of Row
  int m_total_bank_bits = 4;  // bank group + bank bits: 4 = 16 banks (GDDR7), 5 = 32 banks (DDR5)

  void init() override;
  void apply(Request& req) override;
};

namespace {

// GPGPU-Sim hashing.cc ipoly_hash_function(), bank_set_num == 16, unchanged.
int ipoly16(Addr_t higher_bits, int index) {
  auto a = [higher_bits](int i) { return (int)((higher_bits >> i) & 1); };
  auto b = [index](int i) { return (index >> i) & 1; };
  const int n0 = a(11) ^ a(10) ^ a(9) ^ a(8) ^ a(6) ^ a(4) ^ a(3) ^ a(0) ^ b(0);
  const int n1 = a(12) ^ a(8) ^ a(7) ^ a(6) ^ a(5) ^ a(3) ^ a(1) ^ a(0) ^ b(1);
  const int n2 = a(9) ^ a(8) ^ a(7) ^ a(6) ^ a(4) ^ a(2) ^ a(1) ^ b(2);
  const int n3 = a(10) ^ a(9) ^ a(8) ^ a(7) ^ a(5) ^ a(3) ^ a(2) ^ b(3);
  return n0 | (n1 << 1) | (n2 << 2) | (n3 << 3);
}

// 2026-11-14: hashing.cc's 32-bank IPOLY, for DDR5 (8 bank groups x 4 banks = 32 banks a channel).
int ipoly32(Addr_t higher_bits, int index) {
  auto a = [higher_bits](int i) { return (int)((higher_bits >> i) & 1); };
  auto b = [index](int i) { return (index >> i) & 1; };
  const int n0 = a(13) ^ a(12) ^ a(11) ^ a(10) ^ a(9) ^ a(6) ^ a(5) ^ a(3) ^ a(0) ^ b(0);
  const int n1 = a(14) ^ a(13) ^ a(12) ^ a(11) ^ a(10) ^ a(7) ^ a(6) ^ a(4) ^ a(1) ^ b(1);
  const int n2 = a(14) ^ a(10) ^ a(9) ^ a(8) ^ a(7) ^ a(6) ^ a(3) ^ a(2) ^ a(0) ^ b(2);
  const int n3 = a(11) ^ a(10) ^ a(9) ^ a(8) ^ a(7) ^ a(4) ^ a(3) ^ a(1) ^ b(3);
  const int n4 = a(12) ^ a(11) ^ a(10) ^ a(9) ^ a(8) ^ a(5) ^ a(4) ^ a(2) ^ b(4);
  return n0 | (n1 << 1) | (n2 << 2) | (n3 << 3) | (n4 << 4);
}

long long g_trace_left = -1;  // -1: not read yet

}  // namespace

void RoBaRaCoChIpolyBank::init() {
  AddrMapperBase::init();
  const auto& spec = *m_ctrl->m_device.m_spec;
  m_bank_lvl = spec.get_level_id("Bank");
  m_row_lvl = spec.get_level_id("Row");
  m_bg_lvl = spec.has_level("BankGroup") ? spec.get_level_id("BankGroup") : -1;
  m_bank_bits = m_addr_bits[m_bank_lvl - 1];
  const int total_bits = m_bank_bits + (m_bg_lvl >= 0 ? m_addr_bits[m_bg_lvl - 1] : 0);
  if (total_bits != 4 && total_bits != 5) {
    throw std::runtime_error(get_name() + ": " + std::to_string(1 << total_bits) +
                             " banks per channel; only 16 and 32 (the hashing.cc IPOLY sets) are supported");
  }
  m_total_bank_bits = total_bits;
  if (g_trace_left < 0) {
    const char* t = std::getenv("RAMULATOR_ADDR_MAPPER_TRACE");
    g_trace_left = t ? std::atoll(t) : 0;
  }
}

void RoBaRaCoChIpolyBank::apply(Request& req) {
  // RoBaRaCoCh::apply, verbatim.
  req.addr_vec.resize(m_num_mapped_levels + 1, -1);
  Addr_t addr = req.intra_channel_addr >> m_tx_offset;
  req.addr_vec[m_col_idx + 1] = slice_lower_bits(addr, m_addr_bits[m_col_idx]);
  for (int i = 0; i <= m_row_idx; i++) {
    req.addr_vec[i + 1] = slice_lower_bits(addr, m_addr_bits[i]);
  }

  // Bank hash.
  const int linear = (m_bg_lvl >= 0 ? (req.addr_vec[m_bg_lvl] << m_bank_bits) : 0) | req.addr_vec[m_bank_lvl];
  const int hashed = m_total_bank_bits == 5 ? ipoly32((Addr_t)req.addr_vec[m_row_lvl], linear)
                                            : ipoly16((Addr_t)req.addr_vec[m_row_lvl], linear);
  req.addr_vec[m_bank_lvl] = hashed & ((1 << m_bank_bits) - 1);
  if (m_bg_lvl >= 0) req.addr_vec[m_bg_lvl] = hashed >> m_bank_bits;

  if (g_trace_left > 0) {
    g_trace_left--;
    std::fprintf(stderr, "RoBaRaCoChIpolyBank: ch %d intra 0x%llx col %d row %d bank %d -> %d\n",
                 req.addr_vec[0], (unsigned long long)req.intra_channel_addr, req.addr_vec[m_col_idx + 1],
                 req.addr_vec[m_row_lvl], linear, hashed);
  }
}

}  // namespace Ramulator
