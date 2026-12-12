
#include <iostream>
#include <iomanip>
#include <chrono>
#include <string>
#include <vector>
#include <filesystem>
#include <fstream>
#include <algorithm>
#include <exception>

#include <Eigen/Dense>

#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>

#include <patchwork/patchworkpp.h>

#include "lidar_perception/pipeline.hpp"

namespace fs = std::filesystem;

using Clock = std::chrono::steady_clock;

// ============================================
// 1. ESTRUTURAS DE DADOS
// ============================================

struct Configuration
{
    std::string name;
    bool use_patchwork;
    bool roi_first;
    double threshold;
};

struct PipelineResult
{
    Cloud::Ptr obstacles;

    std::vector<pcl::PointIndices> clusters;
    std::vector<Cone> cones;

    std::size_t roi_points = 0;
    std::size_t segmentation_input_points = 0;

    double ground_ms = 0.0;
    double total_ms = 0.0;

    bool success = false;
};

// ============================================
// 2. FUNCOES AUXILIARES
// ============================================

double elapsedMs(
    Clock::time_point start,
    Clock::time_point end
)
{
    return std::chrono::duration<
        double, std::milli
    >(end - start).count();
}

Eigen::MatrixXf pclToEigen(
    const Cloud::ConstPtr& cloud
)
{
    Eigen::MatrixXf matrix(cloud->size(), 4);

    for (std::size_t i = 0; i < cloud->size(); i++)
    {
        matrix(i, 0) = cloud->points[i].x;
        matrix(i, 1) = cloud->points[i].y;
        matrix(i, 2) = cloud->points[i].z;
        matrix(i, 3) = 0.0f;
    }

    return matrix;
}

Cloud::Ptr eigenToPcl(
    const Eigen::MatrixX3f& matrix
)
{
    auto cloud = pcl::make_shared<Cloud>();

    cloud->reserve(matrix.rows());

    for (Eigen::Index i = 0; i < matrix.rows(); i++)
    {
        cloud->push_back(Point(
            matrix(i, 0),
            matrix(i, 1),
            matrix(i, 2)
        ));
    }

    return cloud;
}

// ============================================
// 3. CONFIGURACAO DO PATCHWORK++
// ============================================

patchwork::Params createParams(double threshold)
{
    patchwork::Params params;

    params.verbose = false;
    params.enable_RNR = false;

    params.sensor_height = 0.716;
    params.min_range = 0.5;
    params.max_range = 20.0;

    params.th_dist = threshold;

    return params;
}

// ============================================
// 4. PIPELINE MLESAC
// ============================================

PipelineResult runMlesac(
    const Cloud::ConstPtr& cloud
)
{
    PipelineResult result;

    auto start = Clock::now();

    auto roi = filterROI(cloud);

    result.roi_points = roi->size();
    result.segmentation_input_points = roi->size();

    auto ground_start = Clock::now();

    result.obstacles = removeGround(roi);

    result.ground_ms = elapsedMs(
        ground_start, Clock::now()
    );

    if (!result.obstacles)
    {
        result.total_ms = elapsedMs(
            start, Clock::now()
        );

        return result;
    }

    result.clusters =
        extractClusters(result.obstacles);

    result.cones = detectCones(
        result.obstacles,
        result.clusters
    );

    result.total_ms = elapsedMs(
        start, Clock::now()
    );

    result.success = true;

    return result;
}

// ============================================
// 5. PIPELINE PATCHWORK++
// ============================================

PipelineResult runPatchwork(
    const Cloud::ConstPtr& cloud,
    patchwork::PatchWorkpp& estimator,
    bool roi_first,
    std::size_t roi_points
)
{
    PipelineResult result;

    result.roi_points = roi_points;

    auto start = Clock::now();

    Cloud::ConstPtr segmentation_input = cloud;

    if (roi_first)
    {
        segmentation_input = filterROI(cloud);
    }

    result.segmentation_input_points =
        segmentation_input->size();

    auto matrix = pclToEigen(segmentation_input);

    auto ground_start = Clock::now();

    estimator.estimateGround(matrix);

    result.ground_ms = elapsedMs(
        ground_start, Clock::now()
    );

    auto ground =
        eigenToPcl(estimator.getGround());

    auto nonground =
        eigenToPcl(estimator.getNonground());

    // Verificar se todos os pontos foram classificados.

    if (ground->size() + nonground->size()
        != segmentation_input->size())
    {
        result.total_ms = elapsedMs(
            start, Clock::now()
        );

        return result;
    }

    if (roi_first)
    {
        result.obstacles = nonground;
    }
    else
    {
        result.obstacles = filterROI(nonground);
    }

    result.clusters =
        extractClusters(result.obstacles);

    result.cones = detectCones(
        result.obstacles,
        result.clusters
    );

    result.total_ms = elapsedMs(
        start, Clock::now()
    );

    result.success = true;

    return result;
}

// ============================================
// 6. EXECUTAR UMA CONFIGURACAO
// ============================================

PipelineResult runConfiguration(
    const Cloud::ConstPtr& cloud,
    const Configuration& config,
    std::size_t roi_points
)
{
    if (!config.use_patchwork)
    {
        return runMlesac(cloud);
    }

    // Uma nova instancia por execucao.
    // Evita influencia do estado adaptativo anterior.

    auto params = createParams(config.threshold);

    patchwork::PatchWorkpp estimator(params);

    return runPatchwork(
        cloud,
        estimator,
        config.roi_first,
        roi_points
    );
}

// ============================================
// 7. EXPORTAR METRICAS
// ============================================

void writeResult(
    std::ofstream& csv,
    std::ofstream& centroids_csv,
    const std::string& frame,
    const Configuration& config,
    int iteration,
    std::size_t input_points,
    const PipelineResult& result
)
{
    csv << frame << ","
        << config.name << ","
        << iteration << ","
        << config.threshold << ","
        << input_points << ","
        << result.roi_points << ","
        << result.segmentation_input_points << ",";

    if (!result.success)
    {
        csv << ",,,,,"
            << result.ground_ms << ","
            << result.total_ms << ","
            << "FAIL\n";

        return;
    }

    std::size_t obstacle_points =
        result.obstacles->size();

    std::size_t cone_points = 0;

    for (const auto& cone : result.cones)
    {
        cone_points += cone.point_count;
    }

    std::size_t residual_points =
        obstacle_points - cone_points;

    csv << obstacle_points << ","
        << result.clusters.size() << ","
        << result.cones.size() << ","
        << cone_points << ","
        << residual_points << ","
        << result.ground_ms << ","
        << result.total_ms << ","
        << "OK\n";

    // Exportar as propriedades de cada cone.

    for (std::size_t i = 0;
         i < result.cones.size();
         i++)
    {
        const auto& cone = result.cones[i];

        centroids_csv
            << frame << ","
            << config.name << ","
            << iteration << ","
            << i << ","
            << cone.centroid.x << ","
            << cone.centroid.y << ","
            << cone.centroid.z << ","
            << cone.height << ","
            << cone.width << ","
            << cone.depth << ","
            << cone.point_count << "\n";
    }
}

// ============================================
// 8. PROGRAMA PRINCIPAL
// ============================================

int main(int argc, char** argv)
{
    if (argc < 2 || argc > 3)
    {
        std::cerr
            << "Uso: ./benchmark_ground "
            << "diretorio_pcd [repeticoes]\n";

        return 1;
    }

    fs::path data_dir = argv[1];

    int repetitions = 10;

    if (argc == 3)
    {
        try
        {
            repetitions = std::stoi(argv[2]);
        }
        catch (const std::exception&)
        {
            std::cerr << "Repeticoes invalidas\n";
            return 1;
        }
    }

    if (repetitions <= 0)
    {
        std::cerr << "Repeticoes invalidas\n";
        return 1;
    }

    if (!fs::is_directory(data_dir))
    {
        std::cerr << "Diretorio invalido\n";
        return 1;
    }

    // Configuracoes avaliadas.

    const std::vector<Configuration> configs = {
        {"MLESAC", false, true, 0.03},

        {"PW_002", true, false, 0.02},

        {"PW_003", true, false, 0.03},

        {"PW_005", true, false, 0.05},

        {"PW_003_ROI", true, true, 0.03}
    };

    // Encontrar todos os arquivos PCD.

    std::vector<fs::path> files;

    for (const auto& entry :
         fs::directory_iterator(data_dir))
    {
        if (entry.is_regular_file() &&
            entry.path().extension() == ".pcd")
        {
            files.push_back(entry.path());
        }
    }

    std::sort(files.begin(), files.end());

    if (files.empty())
    {
        std::cerr << "Nenhum PCD encontrado\n";
        return 1;
    }

    // Criar arquivos de resultados.

    std::ofstream csv("benchmark_ground.csv");

    std::ofstream centroids_csv(
        "benchmark_centroids.csv"
    );

    if (!csv || !centroids_csv)
    {
        std::cerr << "Erro ao criar CSV\n";
        return 1;
    }

    csv << std::fixed << std::setprecision(6);

    centroids_csv
        << std::fixed << std::setprecision(6);

    csv
        << "frame,method,iteration,threshold,"
        << "input_points,roi_points,"
        << "segmentation_input_points,"
        << "obstacle_points,clusters,cones,"
        << "cone_points,residual_points,"
        << "segmentation_ms,pipeline_ms,status\n";

    centroids_csv
        << "frame,method,iteration,cone_id,"
        << "x,y,z,height,width,depth,point_count\n";

    std::size_t total_runs =
        files.size() * configs.size() * repetitions;

    std::size_t completed = 0;
    std::size_t failures = 0;
    std::size_t failed_frames = 0;

    std::cout
        << "\n=== BENCHMARK GROUND ===\n"
        << "Nuvens: " << files.size() << "\n"
        << "Configuracoes: " << configs.size() << "\n"
        << "Repeticoes: " << repetitions << "\n"
        << "Execucoes medidas: " << total_runs << "\n";

    auto benchmark_start = Clock::now();

    // Percorrer todas as nuvens.

    for (const auto& file : files)
    {
        auto cloud = pcl::make_shared<Cloud>();

        if (pcl::io::loadPCDFile<Point>(
            file.string(), *cloud
        ) < 0)
        {
            std::cerr
                << "Erro ao carregar "
                << file << "\n";

            failed_frames++;
            continue;
        }

        std::vector<int> valid_indices;

        pcl::removeNaNFromPointCloud(
            *cloud, *cloud, valid_indices
        );

        if (cloud->empty())
        {
            failed_frames++;
            continue;
        }

        std::string frame =
            file.filename().string();

        auto roi = filterROI(cloud);

        std::size_t roi_points = roi->size();

        // Aquecimento: uma execucao por metodo.
        // Resultados nao sao registrados.

        for (const auto& config : configs)
        {
            try
            {
                runConfiguration(
                    cloud, config, roi_points
                );
            }
            catch (const std::exception& e)
            {
                std::cerr
                    << "Falha no aquecimento: "
                    << e.what() << "\n";
            }
        }

        // Execucoes medidas.
        // Alternar a ordem dos metodos.

        for (int iteration = 1;
             iteration <= repetitions;
             iteration++)
        {
            for (std::size_t j = 0;
                 j < configs.size();
                 j++)
            {
                std::size_t index =
                    (j + iteration - 1)
                    % configs.size();

                const auto& config = configs[index];

                PipelineResult result;

                try
                {
                    result = runConfiguration(
                        cloud, config, roi_points
                    );
                }
                catch (const std::exception& e)
                {
                    std::cerr
                        << "Falha: " << e.what()
                        << "\n";
                }

                if (!result.success)
                {
                    failures++;
                }

                writeResult(
                    csv,
                    centroids_csv,
                    frame,
                    config,
                    iteration,
                    cloud->size(),
                    result
                );

                completed++;
            }
        }

        csv.flush();
        centroids_csv.flush();

        std::cout
            << "[" << completed
            << "/" << total_runs << "] "
            << frame
            << " | Falhas: " << failures
            << "\n";
    }

    double benchmark_seconds =
        elapsedMs(
            benchmark_start, Clock::now()
        ) / 1000.0;

    std::cout
        << "\n=== BENCHMARK FINALIZADO ===\n"
        << "Execucoes: " << completed << "\n"
        << "Sucessos: " << completed - failures << "\n"
        << "Falhas: " << failures << "\n"
        << "Nuvens invalidas: " << failed_frames << "\n"
        << "Tempo total: " << benchmark_seconds << " s\n"
        << "CSV: benchmark_ground.csv\n"
        << "CSV: benchmark_centroids.csv\n";

    return failures == 0 && failed_frames == 0 ? 0 : 2;
}
