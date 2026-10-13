#pragma once
#include "scope.hpp"
#include "rank_support.hpp"
#include "utility/math/solve_pnp/pnp_solution.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>
namespace p4init {
struct FrameId {std::uint64_t episode=0,sequence=0;std::int64_t exposure_ns=0;bool operator==(const FrameId&)const=default;};
using FeatureKey=std::array<std::uint64_t,21>;
FeatureKey feature_key(const rmcs::util::CameraFeature&)noexcept;
std::optional<std::size_t> widest_index(std::span<const rmcs::Armor2d>)noexcept;
enum class Policy {Legacy,P4};
enum class Fault {None,BadMask,DuplicateKey,SourceException,ScopeMismatch,CacheUnavailable,FrameMismatch,NestedGuard,FeatureMismatch,FlagsMismatch,EmptySpan,UnknownKey,SpanOrder,MixedGenre,MissingResult};
const char* fault_name(Fault)noexcept;
struct Entry {std::size_t source_index=0;p4scope::Key key{};bool enabled=false;bool fixed_outpost_pitch=false,fixed_normal_pitch=false;bool success=false;std::optional<rmcs::util::RobustPnpSolution::Result> result;std::vector<prank::Record> records;double solve_us=0;};
struct PreparedCache {bool ready=false;Fault fault=Fault::None;FrameId frame{};FeatureKey feature{};std::vector<Entry> entries;std::size_t solve_calls=0;double elapsed_us=0;};
PreparedCache prepare(FrameId,const rmcs::util::CameraFeature&,std::span<const rmcs::Armor2d>,const std::vector<bool>&,Policy);
struct RuntimeState {const PreparedCache*cache=nullptr;Fault fault=Fault::None;std::vector<std::size_t>hits;std::size_t lookups=0,no_widest=0;};
class RuntimeGuard {
 RuntimeState state_;RuntimeState*before_;
 public:
 RuntimeGuard(const PreparedCache&,FrameId expected);
 ~RuntimeGuard();RuntimeGuard(const RuntimeGuard&)=delete;RuntimeGuard&operator=(const RuntimeGuard&)=delete;
 bool fatal()const noexcept{return state_.fault!=Fault::None;}
 const char*reason()const noexcept{return fault_name(state_.fault);}
 const RuntimeState&state()const noexcept{return state_;}
};
struct Lookup {bool active=false,fatal=false,no_widest=false;const Entry*selected=nullptr;};
Lookup lookup(std::span<const rmcs::Armor2d>,const rmcs::util::CameraFeature&,bool fixed_outpost_pitch=false,bool fixed_normal_pitch=false)noexcept;
}
