#pragma once

#include <cstdint>

namespace mechsim::controller::detail {

// The vendored client's process-wide callback table (its patch 0002): the entries open connections hold and its size.
struct CallbackTableUse {
    std::int32_t in_use = 0;
    std::int32_t capacity = 0;
};

CallbackTableUse renode_callback_table_use();

}  // namespace mechsim::controller::detail
