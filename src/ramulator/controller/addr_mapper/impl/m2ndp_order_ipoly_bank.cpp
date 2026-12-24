// M2NDPOrderIpolyBank (2026-12-15): M2NDPOrder (m2ndp_order.cpp, left untouched) followed by the bank hash of
// RoBaRaCoChIpolyBank: {bank group, bank} is replaced by ipoly32(row, {bank group, bank}), the 32-way IPOLY(37) of
// GPGPU-Sim's hashing.cc. The NDP side does the same with dram_bank_ipoly=1 (m2ndp-detour extern/ramulator/Ramulator.cc
// decode_addr_vec). Fixed row: a permutation of the 32 banks. 32 banks (8 groups x 4) and one rank only.
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "ramulator/controller/addr_mapper/i_addr_mapper.h"
#include "ramulator/controller/addr_mapper/addr_mapper_base.h"

namespace Ramulator {

namespace {
long long g_m2ndp_order_ipoly_trace_left = -1;  // RAMULATOR_ADDR_MAPPER_TRACE=N prints the first N splits

// hashing.cc ipoly_hash_function(), bank_set_num == 32 (as in ro_ba_ra_co_ch_ipoly_bank.cpp).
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
}

class M2NDPOrderIpolyBank : public IAddrMapper, public AddrMapperBase {
  RAMULATOR_REGISTER_IMPLEMENTATION_DERIVED(IAddrMapper, M2NDPOrderIpolyBank, AddrMapperBase, "M2NDPOrderIpolyBank")

  int m_col_low_bits = 2;
  int m_rank_lvl = -1, m_bg_lvl = -1, m_bank_lvl = -1, m_row_lvl = -1, m_col_lvl = -1;

  void init() override;
  void apply(Request& req) override;
};

void M2NDPOrderIpolyBank::init() {
  AddrMapperBase::init();
  RAMULATOR_PARSE_PARAM(m_col_low_bits, int, "col_low_bits").default_val(2);
  const auto& spec = *m_ctrl->m_device.m_spec;
  if (!spec.has_level("BankGroup") || !spec.has_level("Rank"))
    throw std::runtime_error(get_name() + ": needs Rank and BankGroup levels (the M2NDP split is for DDR4/DDR5)");
  m_rank_lvl = spec.get_level_id("Rank");
  m_bg_lvl = spec.get_level_id("BankGroup");
  m_bank_lvl = spec.get_level_id("Bank");
  m_row_lvl = spec.get_level_id("Row");
  m_col_lvl = m_col_idx + 1;
  if (m_addr_bits[m_bg_lvl - 1] < 1 || m_addr_bits[m_col_idx] < m_col_low_bits)
    throw std::runtime_error(get_name() + ": too few bank-group or column bits for this split");
  if (m_addr_bits[m_bg_lvl - 1] + m_addr_bits[m_bank_lvl - 1] != 5 || m_addr_bits[m_rank_lvl - 1] != 0)
    throw std::runtime_error(get_name() + ": needs 32 banks and one rank per channel");
  if (g_m2ndp_order_ipoly_trace_left < 0) {
    const char* t = std::getenv("RAMULATOR_ADDR_MAPPER_TRACE");
    g_m2ndp_order_ipoly_trace_left = t ? std::atoll(t) : 0;
  }
}

void M2NDPOrderIpolyBank::apply(Request& req) {
  req.addr_vec.resize(m_num_mapped_levels + 1, -1);
  Addr_t addr = req.intra_channel_addr >> m_tx_offset;
  const int col_bits = m_addr_bits[m_col_idx];
  const int bg_bits = m_addr_bits[m_bg_lvl - 1];
  int col = slice_lower_bits(addr, m_col_low_bits);
  int bg = slice_lower_bits(addr, 1);
  col |= slice_lower_bits(addr, col_bits - m_col_low_bits) << m_col_low_bits;
  req.addr_vec[m_rank_lvl] = slice_lower_bits(addr, m_addr_bits[m_rank_lvl - 1]);
  bg |= slice_lower_bits(addr, bg_bits - 1) << 1;
  req.addr_vec[m_bank_lvl] = slice_lower_bits(addr, m_addr_bits[m_bank_lvl - 1]);
  req.addr_vec[m_row_lvl] = slice_lower_bits(addr, m_addr_bits[m_row_lvl - 1]);
  const int bank_bits = m_addr_bits[m_bank_lvl - 1];
  const int hashed = ipoly32((Addr_t)req.addr_vec[m_row_lvl], (bg << bank_bits) | req.addr_vec[m_bank_lvl]);
  req.addr_vec[m_bank_lvl] = hashed & ((1 << bank_bits) - 1);
  bg = hashed >> bank_bits;
  req.addr_vec[m_bg_lvl] = bg;
  req.addr_vec[m_col_lvl] = col;
  if (g_m2ndp_order_ipoly_trace_left > 0) {
    g_m2ndp_order_ipoly_trace_left--;
    std::fprintf(stderr, "M2NDPOrderIpolyBank: ch %d intra 0x%llx rank %d bg %d bank %d row %d col %d\n", req.addr_vec[0],
                 (unsigned long long)req.intra_channel_addr, req.addr_vec[m_rank_lvl], req.addr_vec[m_bg_lvl],
                 req.addr_vec[m_bank_lvl], req.addr_vec[m_row_lvl], req.addr_vec[m_col_lvl]);
  }
}

}  // namespace Ramulator
