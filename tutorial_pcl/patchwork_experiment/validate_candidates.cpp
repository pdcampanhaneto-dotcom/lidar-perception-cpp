#include <cmath>
#include <utility>
#include <pcl/visualization/pcl_visualizer.h>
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


struct CandidatePair
{
    std::size_t mlesac_index;
    std::size_t patchwork_index;

    double distance;
};

struct MatchingResult
{
    std::vector<CandidatePair> matched;

    std::vector<std::size_t> only_mlesac;
    std::vector<std::size_t> only_patchwork;
};

MatchingResult matchCandidates(
    const std::vector<Cone>& mlesac,
    const std::vector<Cone>& patchwork,
    double max_distance = 0.15
)
{
    MatchingResult result;

    std::vector<CandidatePair> possible_pairs;

    // Encontrar todas as associacoes possiveis.

    for (std::size_t i = 0; i < mlesac.size(); i++)
    {
        for (std::size_t j = 0; j < patchwork.size(); j++)
        {
            double dx =
                mlesac[i].centroid.x -
                patchwork[j].centroid.x;

            double dy =
                mlesac[i].centroid.y -
                patchwork[j].centroid.y;

            double distance = std::hypot(dx, dy);

            if (distance <= max_distance)
            {
                possible_pairs.push_back({
                    i, j, distance
                });
            }
        }
    }

    // Ordenar da menor para a maior distancia.

    std::sort(
        possible_pairs.begin(),
        possible_pairs.end(),

        [](const CandidatePair& a,
           const CandidatePair& b)
        {
            if (a.distance != b.distance)
                return a.distance < b.distance;

            if (a.mlesac_index != b.mlesac_index)
                return a.mlesac_index < b.mlesac_index;

            return a.patchwork_index < b.patchwork_index;
        }
    );

    std::vector<bool> used_mlesac(
        mlesac.size(), false
    );

    std::vector<bool> used_patchwork(
        patchwork.size(), false
    );

    // Selecionar pares sem reutilizar candidatos.

    for (const auto& pair : possible_pairs)
    {
        if (used_mlesac[pair.mlesac_index] ||
            used_patchwork[pair.patchwork_index])
        {
            continue;
        }

        result.matched.push_back(pair);

        used_mlesac[pair.mlesac_index] = true;

        used_patchwork[pair.patchwork_index] = true;
    }

    // Identificar candidatos sem correspondencia.

    for (std::size_t i = 0; i < mlesac.size(); i++)
    {
        if (!used_mlesac[i])
        {
            result.only_mlesac.push_back(i);
        }
    }

    for (std::size_t i = 0; i < patchwork.size(); i++)
    {
        if (!used_patchwork[i])
        {
            result.only_patchwork.push_back(i);
        }
    }

    return result;
}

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

std::vector<Cloud::Ptr> recoverCandidateClouds(
    const PipelineResult& result
)
{
    std::vector<Cloud::Ptr> candidate_clouds;

    for (const auto& cluster : result.clusters)
    {
        // Classificar apenas este cluster.

        std::vector<pcl::PointIndices> single_cluster{
            cluster
        };

        auto detected = detectCones(
            result.obstacles,
            single_cluster
        );

        // Ignorar clusters rejeitados.

        if (detected.empty())
        {
            continue;
        }

        // Recuperar os pontos reais do candidato.

        auto candidate_cloud =
            pcl::make_shared<Cloud>();

        candidate_cloud->reserve(
            cluster.indices.size()
        );

        for (int index : cluster.indices)
        {
            candidate_cloud->push_back(
                result.obstacles->points[index]
            );
        }

        candidate_clouds.push_back(candidate_cloud);
    }

    return candidate_clouds;
}

void addCandidateCloud(
    pcl::visualization::PCLVisualizer& viewer,
    const Cloud::ConstPtr& cloud,
    const std::string& id,
    int r,
    int g,
    int b
)
{
    pcl::visualization::
        PointCloudColorHandlerCustom<Point>
        color(cloud, r, g, b);

    viewer.addPointCloud<Point>(
        cloud,
        color,
        id + "_points"
    );

    viewer.setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        5,
        id + "_points"
    );
}

void addCandidateMarker(
    pcl::visualization::PCLVisualizer& viewer,
    const Cone& cone,
    const std::string& id,
    double r,
    double g,
    double b
)
{
    Point label_position = cone.centroid;

    label_position.z += 0.15f;

    viewer.addText3D(
        id,
        label_position,
        0.07,
        r, g, b,
        id + "_label"
    );
}

void printCandidate(
    const Cone& cone,
    const std::string& id
)
{
    std::cout
        << id
        << " | X: " << cone.centroid.x
        << " | Y: " << cone.centroid.y
        << " | Z: " << cone.centroid.z
        << " | Altura: " << cone.height
        << " | Largura: " << cone.width
        << " | Profundidade: " << cone.depth
        << " | Pontos: " << cone.point_count
        << "\n";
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
    if (argc != 2)
    {
        std::cerr
            << "Uso: ./validate_candidates arquivo.pcd\n";

        return 1;
    }

    // 1. Carregar a nuvem original.

    auto cloud = pcl::make_shared<Cloud>();

    if (pcl::io::loadPCDFile<Point>(
        argv[1], *cloud
    ) < 0)
    {
        std::cerr << "Erro ao carregar PCD\n";

        return 1;
    }

    std::vector<int> valid_indices;

    pcl::removeNaNFromPointCloud(
        *cloud, *cloud, valid_indices
    );

    if (cloud->empty())
    {
        std::cerr << "Nuvem vazia\n";

        return 1;
    }

    auto roi = filterROI(cloud);

    // 2. Executar MLESAC.

    auto mlesac = runMlesac(cloud);

    // 3. Executar Patchwork++ com ROI previo.

    auto params = createParams(0.03);

    patchwork::PatchWorkpp estimator(params);

    auto patchwork = runPatchwork(
        cloud,
        estimator,
        true,
        roi->size()
    );

    if (!mlesac.success || !patchwork.success)
    {
        std::cerr << "Falha em uma das pipelines\n";

        return 2;
    }

    // 4. Associar centroides.

    auto matching = matchCandidates(
        mlesac.cones,
        patchwork.cones,
        0.15
    );

    // 5. Imprimir resultados.

    std::cout << std::fixed
              << std::setprecision(4);

    std::cout
        << "\n=== VALIDACAO DE CANDIDATOS ===\n"
        << "Arquivo: " << argv[1] << "\n"
        << "Pontos originais: " << cloud->size() << "\n"
        << "Pontos no ROI: " << roi->size() << "\n"
        << "MLESAC: " << mlesac.cones.size() << "\n"
        << "Patchwork++: " << patchwork.cones.size() << "\n"
        << "Associados: " << matching.matched.size() << "\n"
        << "Exclusivos MLESAC: "
        << matching.only_mlesac.size() << "\n"
        << "Exclusivos Patchwork++: "
        << matching.only_patchwork.size() << "\n";

    std::cout
        << "\n=== EXCLUSIVOS PATCHWORK++ ===\n";

    for (std::size_t i = 0;
         i < matching.only_patchwork.size();
         i++)
    {
        auto index = matching.only_patchwork[i];

        printCandidate(
            patchwork.cones[index],
            "P" + std::to_string(i + 1)
        );
    }

    std::cout
        << "\n=== EXCLUSIVOS MLESAC ===\n";

    for (std::size_t i = 0;
         i < matching.only_mlesac.size();
         i++)
    {
        auto index = matching.only_mlesac[i];

        printCandidate(
            mlesac.cones[index],
            "M" + std::to_string(i + 1)
        );
    }

auto mlesac_clouds =
    recoverCandidateClouds(mlesac);

auto patchwork_clouds =
    recoverCandidateClouds(patchwork);

// Verificar a correspondencia dos vetores.

if (
    mlesac_clouds.size() != mlesac.cones.size() ||
    patchwork_clouds.size() != patchwork.cones.size()
)
{
    std::cerr
        << "Erro na recuperacao dos clusters\n";

    return 3;
}

std::cout
    << "\n=== CLUSTERS RECUPERADOS ===\n"
    << "MLESAC: "
    << mlesac_clouds.size() << "\n"
    << "Patchwork++: "
    << patchwork_clouds.size() << "\n";

    // 6. Criar visualizador.

    pcl::visualization::PCLVisualizer viewer(
        "Validacao de candidatos"
    );

    viewer.setBackgroundColor(
        0.04, 0.04, 0.04
    );

    viewer.setSize(1400, 900);

    // Nuvem original no ROI, em cinza.

    pcl::visualization::
        PointCloudColorHandlerCustom<Point>
        roi_color(roi, 130, 130, 130);

    viewer.addPointCloud<Point>(
        roi,
        roi_color,
        "original_roi"
    );

    viewer.setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE,
        2,
        "original_roi"
    );

    // 7. Candidatos associados: verde.

for (std::size_t i = 0;
     i < matching.matched.size();
     i++)
{
    const auto& pair = matching.matched[i];

    std::string id =
        "C" + std::to_string(i + 1);

    addCandidateCloud(
        viewer,
        mlesac_clouds[pair.mlesac_index],
        id + "_mlesac",
        0, 255, 76
    );

    addCandidateCloud(
        viewer,
        patchwork_clouds[pair.patchwork_index],
        id + "_patchwork",
        0, 255, 76
    );

    addCandidateMarker(
        viewer,
        patchwork.cones[pair.patchwork_index],
        id,
        0.0, 1.0, 0.3
    );
}

// 8. Exclusivos Patchwork++: azul.

for (std::size_t i = 0;
     i < matching.only_patchwork.size();
     i++)
{
    auto index = matching.only_patchwork[i];

    std::string id =
        "P" + std::to_string(i + 1);

    addCandidateCloud(
        viewer,
        patchwork_clouds[index],
        id,
        26, 128, 255
    );

    addCandidateMarker(
        viewer,
        patchwork.cones[index],
        id,
        0.1, 0.5, 1.0
    );
}

// 9. Exclusivos MLESAC: laranja.

for (std::size_t i = 0;
     i < matching.only_mlesac.size();
     i++)
{
    auto index = matching.only_mlesac[i];

    std::string id =
        "M" + std::to_string(i + 1);

    addCandidateCloud(
        viewer,
        mlesac_clouds[index],
        id,
        255, 128, 0
    );

    addCandidateMarker(
        viewer,
        mlesac.cones[index],
        id,
        1.0, 0.5, 0.0
    );
}

    // 10. Legenda.

    viewer.addText(
        "Verde: ambos os algoritmos",
        10, 70, 15,
        0.0, 1.0, 0.3,
        "legend_common"
    );

    viewer.addText(
        "Azul: exclusivo Patchwork++",
        10, 45, 15,
        0.1, 0.5, 1.0,
        "legend_patchwork"
    );

    viewer.addText(
        "Laranja: exclusivo MLESAC",
        10, 20, 15,
        1.0, 0.5, 0.0,
        "legend_mlesac"
    );

    viewer.addCoordinateSystem(0.5);

    viewer.initCameraParameters();

    // Vista superior inicial.

    viewer.setCameraPosition(
        0.0, 4.0, 10.0,
        0.0, 4.0, 0.0,
        0.0, 1.0, 0.0
    );

    viewer.spin();

    return 0;
}
