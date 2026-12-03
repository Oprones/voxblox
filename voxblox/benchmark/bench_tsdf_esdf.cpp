#include <benchmark/benchmark.h>
#include <cmath>
#include <memory>
#include <random>

#include <voxblox/core/esdf_map.h>
#include <voxblox/core/tsdf_map.h>
#include <voxblox/integrator/esdf_integrator.h>
#include <voxblox/integrator/tsdf_integrator.h>

namespace {

void makeSyntheticScan(size_t n_points, voxblox::Pointcloud* points,
                       voxblox::Colors* colors, uint32_t seed = 42) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<float> az_dist(0.0f,
                                                2.0f * static_cast<float>(M_PI));
  std::uniform_real_distribution<float> el_dist(-0.45f, 0.45f);
  std::uniform_real_distribution<float> r_dist(2.0f, 12.0f);

  points->clear();
  colors->clear();
  points->reserve(n_points);
  colors->reserve(n_points);
  for (size_t i = 0; i < n_points; ++i) {
    float az = az_dist(rng);
    float el = el_dist(rng);
    float r = r_dist(rng);
    float x = r * std::cos(el) * std::cos(az);
    float y = r * std::cos(el) * std::sin(az);
    float z = r * std::sin(el);
    points->emplace_back(x, y, z);
    colors->emplace_back(128, 128, 128, 255);
  }
}

static void BM_MergedTsdfIntegrate_ScanSweep(benchmark::State& state) {
  const size_t n_pts = static_cast<size_t>(state.range(0));
  voxblox::TsdfMap::Config map_cfg;
  map_cfg.tsdf_voxel_size = 0.2f;
  map_cfg.tsdf_voxels_per_side = 16;

  voxblox::TsdfIntegratorBase::Config int_cfg;
  int_cfg.default_truncation_distance = 0.8f;
  int_cfg.max_ray_length_m = 15.0f;

  voxblox::Pointcloud pts;
  voxblox::Colors colors;
  makeSyntheticScan(n_pts, &pts, &colors);

  voxblox::TsdfMap tsdf_map(map_cfg);
  voxblox::MergedTsdfIntegrator integrator(int_cfg, tsdf_map.getTsdfLayerPtr());
  voxblox::Transformation T_G_C;

  for (auto _ : state) {
    integrator.integratePointCloud(T_G_C, pts, colors);
  }
  state.counters["allocated_blocks"] =
      static_cast<double>(tsdf_map.getTsdfLayer().getNumberOfAllocatedBlocks());
  state.SetItemsProcessed(state.iterations() * static_cast<int64_t>(n_pts));
}
BENCHMARK(BM_MergedTsdfIntegrate_ScanSweep)
    ->Arg(1000)
    ->Arg(10000)
    ->Arg(30000)
    ->Unit(benchmark::kMillisecond);

static void BM_FastTsdfIntegrate_ScanSweep(benchmark::State& state) {
  const size_t n_pts = static_cast<size_t>(state.range(0));
  voxblox::TsdfMap::Config map_cfg;
  map_cfg.tsdf_voxel_size = 0.2f;
  map_cfg.tsdf_voxels_per_side = 16;

  voxblox::TsdfIntegratorBase::Config int_cfg;
  int_cfg.default_truncation_distance = 0.8f;
  int_cfg.max_ray_length_m = 15.0f;

  voxblox::Pointcloud pts;
  voxblox::Colors colors;
  makeSyntheticScan(n_pts, &pts, &colors);

  voxblox::TsdfMap tsdf_map(map_cfg);
  voxblox::FastTsdfIntegrator integrator(int_cfg, tsdf_map.getTsdfLayerPtr());
  voxblox::Transformation T_G_C;

  for (auto _ : state) {
    integrator.integratePointCloud(T_G_C, pts, colors);
  }
  state.counters["allocated_blocks"] =
      static_cast<double>(tsdf_map.getTsdfLayer().getNumberOfAllocatedBlocks());
  state.SetItemsProcessed(state.iterations() * static_cast<int64_t>(n_pts));
}
BENCHMARK(BM_FastTsdfIntegrate_ScanSweep)
    ->Arg(1000)
    ->Arg(10000)
    ->Arg(30000)
    ->Unit(benchmark::kMillisecond);

static void BM_EsdfIncrementalUpdate(benchmark::State& state) {
  voxblox::TsdfMap::Config tsdf_cfg;
  tsdf_cfg.tsdf_voxel_size = 0.2f;
  tsdf_cfg.tsdf_voxels_per_side = 16;

  voxblox::EsdfMap::Config esdf_cfg;
  esdf_cfg.esdf_voxel_size = 0.2f;
  esdf_cfg.esdf_voxels_per_side = 16;

  voxblox::TsdfIntegratorBase::Config tsdf_int_cfg;
  tsdf_int_cfg.default_truncation_distance = 0.8f;
  tsdf_int_cfg.max_ray_length_m = 12.0f;

  voxblox::EsdfIntegrator::Config esdf_int_cfg;
  esdf_int_cfg.max_distance_m = 2.0f;

  voxblox::TsdfMap tsdf_map(tsdf_cfg);
  voxblox::EsdfMap esdf_map(esdf_cfg);
  voxblox::MergedTsdfIntegrator tsdf_integrator(tsdf_int_cfg,
                                                tsdf_map.getTsdfLayerPtr());
  voxblox::EsdfIntegrator esdf_integrator(
      esdf_int_cfg, tsdf_map.getTsdfLayerPtr(), esdf_map.getEsdfLayerPtr());

  voxblox::Pointcloud pts;
  voxblox::Colors colors;
  makeSyntheticScan(10000, &pts, &colors);
  voxblox::Transformation T_G_C;

  // Warmup
  tsdf_integrator.integratePointCloud(T_G_C, pts, colors);
  esdf_integrator.updateFromTsdfLayer(true);

  float dx = 0.0f;
  for (auto _ : state) {
    dx += 0.25f;
    voxblox::Transformation T_move(
        voxblox::Transformation::Rotation(),
        voxblox::Transformation::Position(dx, 0.0f, 0.0f));
    tsdf_integrator.integratePointCloud(T_move, pts, colors);
    esdf_integrator.updateFromTsdfLayer(true);
  }
  state.counters["esdf_blocks"] =
      static_cast<double>(esdf_map.getEsdfLayer().getNumberOfAllocatedBlocks());
}
BENCHMARK(BM_EsdfIncrementalUpdate)->Unit(benchmark::kMillisecond);

}  // namespace

BENCHMARK_MAIN();
