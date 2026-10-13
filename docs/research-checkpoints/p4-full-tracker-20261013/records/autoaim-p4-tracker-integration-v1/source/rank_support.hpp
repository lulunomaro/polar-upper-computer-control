#pragma once
#include "selection.hpp"
#include "scope.hpp"
#include <vector>
namespace prank {
struct Record {int raw_branches=0,eligible=0,legacy=-1,proposed=-1,chosen=-1;bool success=false,extra_exception=false,rank_enabled=false;std::string reason="source_rejected";std::vector<Score> scores;};
inline thread_local std::vector<Record>* records=nullptr;
}

namespace prank {struct Capture {std::vector<Record>* before; explicit Capture(std::vector<Record>&r):before(records){records=&r;}~Capture(){records=before;}Capture(const Capture&)=delete;Capture&operator=(const Capture&)=delete;};}
