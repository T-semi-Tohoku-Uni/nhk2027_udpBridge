#pragma once

#include <cstdint>

class SequenceTracker {
public:
  void begin_batch() {
    has_candidate_ = false;
    has_anchor_ = has_last_seq_;
    anchor_seq_ = last_seq_;
    best_diff_ = 0;
  }

  bool consider(uint16_t seq) {
    if (!has_anchor_) {
      has_anchor_ = true;
      anchor_seq_ = seq;
      selected_seq_ = seq;
      best_diff_ = 0;
      has_candidate_ = true;
      return true;
    }

    const uint16_t diff = static_cast<uint16_t>(seq - anchor_seq_);
    if (diff == 0 || diff >= 0x8000) {
      return false;
    }
    if (has_candidate_ && diff <= best_diff_) {
      return false;
    }

    selected_seq_ = seq;
    best_diff_ = diff;
    has_candidate_ = true;
    return true;
  }

  bool has_candidate() const { return has_candidate_; }
  uint16_t selected_sequence() const { return selected_seq_; }

  void commit() {
    if (has_candidate_) {
      last_seq_ = selected_seq_;
      has_last_seq_ = true;
    }
  }

  void reset() {
    has_last_seq_ = false;
    has_candidate_ = false;
    has_anchor_ = false;
    best_diff_ = 0;
  }

private:
  uint16_t last_seq_ = 0;
  uint16_t anchor_seq_ = 0;
  uint16_t selected_seq_ = 0;
  uint16_t best_diff_ = 0;
  bool has_last_seq_ = false;
  bool has_anchor_ = false;
  bool has_candidate_ = false;
};
