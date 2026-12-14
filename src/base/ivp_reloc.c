#include "base/ivp_reloc_internal.h"

IVP_RELOC_THREAD_LOCAL uintptr_t ivp_reloc_tls_base = 0u;
IVP_RELOC_THREAD_LOCAL size_t    ivp_reloc_tls_capacity = 0u;
