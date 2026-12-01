#pragma once

#include <string>

namespace tour
{
// The Python entry point passes the location of the same examples/config directory.
int RunCommand(int argc, const char * const argv[], const std::string & config_directory = {});
}  // namespace tour
