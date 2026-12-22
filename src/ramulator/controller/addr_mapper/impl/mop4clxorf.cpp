#include "ramulator/controller/addr_mapper/i_addr_mapper.h"
#include "ramulator/controller/addr_mapper/addr_mapper_base.h"

namespace Ramulator {

// MOP4CLXOR's bit order, with the levels above the row XORed by every row bit, folded to their joint width, in place
// of the column bits: addresses a power of two apart, however far, spread over the banks.
class MOP4CLXORF : public IAddrMapper, public AddrMapperBase {
  RAMULATOR_REGISTER_IMPLEMENTATION_DERIVED(IAddrMapper, MOP4CLXORF, AddrMapperBase, "MOP4CLXORF")
  void init() override;
  void apply(Request& req) override;

 private:
  int m_fold_bits = 0;  // the bits of the levels above the row
};

void MOP4CLXORF::init() {
  AddrMapperBase::init();
  for (int i = 0; i < m_row_idx; i++) {
    m_fold_bits += m_addr_bits[i];
  }
}

void MOP4CLXORF::apply(Request& req) {
  req.addr_vec.resize(m_num_mapped_levels + 1, -1);
  Addr_t addr = req.intra_channel_addr >> m_tx_offset;
  // Low 2 column bits
  req.addr_vec[m_col_idx + 1] = slice_lower_bits(addr, 2);
  // Levels 0 through row_idx-1 (rank, bankgroup, bank, etc.)
  for (int i = 0; i < m_row_idx; i++) {
    req.addr_vec[i + 1] = slice_lower_bits(addr, m_addr_bits[i]);
  }
  // Remaining column bits
  req.addr_vec[m_col_idx + 1] += slice_lower_bits(addr, m_addr_bits[m_col_idx] - 2) << 2;
  // Row bits (whatever remains)
  req.addr_vec[m_row_idx + 1] = static_cast<int>(addr);

  // XOR the levels above the row with the folded row bits
  if (m_fold_bits == 0) {
    return;
  }
  Addr_t fold = 0;
  for (auto row = static_cast<uint32_t>(req.addr_vec[m_row_idx + 1]); row; row >>= m_fold_bits) {
    fold ^= row & ((Addr_t(1) << m_fold_bits) - 1);
  }
  for (int i = 0; i < m_row_idx; i++) {
    req.addr_vec[i + 1] ^= static_cast<int>(slice_lower_bits(fold, m_addr_bits[i]));
  }
}

}  // namespace Ramulator
