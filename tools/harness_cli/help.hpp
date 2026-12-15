#ifndef HARNESS_CLI_HELP_HPP
#define HARNESS_CLI_HELP_HPP

#include <string>

namespace harness::cli {

void print_help();
bool print_command_help(const std::string &command);

}  // namespace harness::cli

#endif  // HARNESS_CLI_HELP_HPP
