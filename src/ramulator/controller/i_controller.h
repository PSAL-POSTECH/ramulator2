#ifndef RAMULATOR_CONTROLLER_I_CONTROLLER_H
#define RAMULATOR_CONTROLLER_I_CONTROLLER_H

#include <list>

#include "ramulator/base/base.h"

namespace Ramulator {

class IController {
  RAMULATOR_REGISTER_INTERFACE(IController, "controller");

 public:
  int m_channel_id = -1;
  Clk_t m_clk = 0;
  unsigned int m_clock_ratio = 1;

  void print_stats(std::ostream& os) { m_impl->print_stats(os); }
  ConfigNode collect_stats() const { return m_impl->collect_stats(); }

  virtual void set_channel_id(int channel_id) {
    m_channel_id = channel_id;
  }

  virtual bool send(Request& req) = 0;
  virtual bool priority_send(Request& req) = 0;
  virtual void tick() = 0;

  virtual int get_tx_bytes() const = 0;
  virtual int get_num_levels() const = 0;
  virtual float get_tCK() const = 0;

  // Is the buffer a request of this type would land in already at capacity?
  // send() reports the same by returning false, but a host simulator has to
  // decide whether to dequeue on its own side before it has a Request to
  // offer (gpgpu-sim / FlashGPU-Sim dram_t::full(is_write)). Per request type,
  // as Ramulator1's Controller<T>::full(Request::Type).
  virtual bool is_full(bool is_write) const = 0;
};

struct ReqBuffer {
  std::list<Request> buffer;
  size_t max_size;

  explicit ReqBuffer(size_t max_size = 32) : max_size(max_size) {
  }

  using iterator = std::list<Request>::iterator;
  iterator begin() {
    return buffer.begin();
  }
  iterator end() {
    return buffer.end();
  }

  size_t size() const {
    return buffer.size();
  }

  bool enqueue(const Request& request) {
    if (buffer.size() < max_size) {
      buffer.push_back(request);
      return true;
    }
    return false;
  }

  bool enqueue(Request&& request) {
    if (buffer.size() < max_size) {
      buffer.push_back(std::move(request));
      return true;
    }
    return false;
  }

  void remove(iterator it) {
    buffer.erase(it);
  }
};

}  // namespace Ramulator

#endif  // RAMULATOR_CONTROLLER_I_CONTROLLER_H
