#pragma once
#include <string>
namespace harness::cli {
int operator_main(const std::string &command, int argc, char **argv);
int lifecycle_main(const std::string &command, int argc, char **argv);
}
