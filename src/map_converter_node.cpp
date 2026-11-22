/**
 * Projeto: WorldAntonio
 * Arquivo: map_converter_node.cpp
 * Descrição: Nó ROS 2 Humble em C++17 responsável por ler o mapa em texto plano
 *            (0 = livre, 1 = obstáculo) gerado pelo explorer_node e convertê-lo
 *            para o formato padrão Portable Gray Map (.pgm) + metadados (.yaml).
 */

#include <rclcpp/rclcpp.hpp>

#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cstdlib>
#include <iomanip>

class WorldAntonioMapConverter : public rclcpp::Node {
public:
    WorldAntonioMapConverter() : Node("world_antonio_map_converter") {
        // Parâmetros espaciais idênticos aos utilizados na grade do explorer_node.cpp
        resolucao_ = 0.10;   // 10 cm por pixel
        origem_x_  = -12.5;  // Coordenada X do canto inferior esquerdo (metros)
        origem_y_  = -12.5;  // Coordenada Y do canto inferior esquerdo (metros)
        origem_yaw_ = 0.0;   // Orientação inicial (radianos)

        // Caminhos dos arquivos de entrada e saída na pasta output do projeto
        std::string pasta_base = std::string(std::getenv("HOME")) + "/ros2_ws/src/WorldAntonio/output/";
        caminho_txt_  = pasta_base + "mapa_world_antonio.txt";
        caminho_pgm_  = pasta_base + "mapa_world_antonio.pgm";
        caminho_yaml_ = pasta_base + "mapa_world_antonio.yaml";

        RCLCPP_INFO(this->get_logger(), "Iniciando conversao do mapa: %s", caminho_txt_.c_str());

        if (executarConversao()) {
            RCLCPP_INFO(this->get_logger(), "Conversao concluida com sucesso!");
            RCLCPP_INFO(this->get_logger(), " -> Imagem PGM salva em: %s", caminho_pgm_.c_str());
            RCLCPP_INFO(this->get_logger(), " -> Metadados YAML salvos em: %s", caminho_yaml_.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(), "Falha ao converter o mapa. Verifique se %s existe.", caminho_txt_.c_str());
        }
    }

private:
    double resolucao_;
    double origem_x_;
    double origem_y_;
    double origem_yaw_;

    std::string caminho_txt_;
    std::string caminho_pgm_;
    std::string caminho_yaml_;

    // =========================================================================
    // LÊ O ARQUIVO TXT E GERA O PAR .PGM E .YAML
    // =========================================================================
    bool executarConversao() {
        std::ifstream arquivo_txt(caminho_txt_);
        if (!arquivo_txt.is_open()) {
            return false;
        }

        // Matriz que armazenará as linhas lidas do arquivo texto
        std::vector<std::vector<int>> grade;
        std::string linha;

        while (std::getline(arquivo_txt, linha)) {
            if (linha.empty()) continue;

            std::istringstream iss(linha);
            std::vector<int> linha_valores;
            int valor = 0;

            while (iss >> valor) {
                linha_valores.push_back(valor);
            }

            if (!linha_valores.empty()) {
                grade.push_back(linha_valores);
            }
        }
        arquivo_txt.close();

        if (grade.empty() || grade[0].empty()) {
            RCLCPP_ERROR(this->get_logger(), "O arquivo TXT esta vazio ou mal formatado.");
            return false;
        }

        const size_t altura = grade.size();
        const size_t largura = grade[0].size();

        // Verifica consistência de largura em todas as linhas
        for (size_t y = 0; y < altura; ++y) {
            if (grade[y].size() != largura) {
                RCLCPP_ERROR(this->get_logger(), "Inconsistencia nas dimensoes da linha %zu.", y);
                return false;
            }
        }

        // Gera os dois arquivos de saída
        if (!salvarPGM(grade, largura, altura)) {
            return false;
        }

        if (!salvarYAML()) {
            return false;
        }

        return true;
    }

    // =========================================================================
    // GRAVAÇÃO DO ARQUIVO PORTABLE GRAY MAP (.PGM - Formato P2 ASCII)
    // =========================================================================
    bool salvarPGM(const std::vector<std::vector<int>>& grade, size_t largura, size_t altura) {
        std::ofstream arquivo_pgm(caminho_pgm_, std::ios::out | std::ios::trunc);
        if (!arquivo_pgm.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Nao foi possivel criar o arquivo PGM: %s", caminho_pgm_.c_str());
            return false;
        }

        // Cabeçalho padrão PGM P2:
        // P2 = Magic number para escala de cinza ASCII
        // largura altura = dimensões da imagem em pixels
        // 255 = valor máximo de intensidade (branco puro)
        arquivo_pgm << "P2\n";
        arquivo_pgm << "# Gerado pelo no map_converter_node do projeto WorldAntonio\n";
        arquivo_pgm << largura << " " << altura << "\n";
        arquivo_pgm << "255\n";

        // No padrão ROS map_server (com negate: 0):
        // 0   = Preto (Obstáculo ocupado)
        // 254 = Branco (Espaço livre)
        // 205 = Cinza (Desconhecido - não usado pois o TXT é binário 0/1)
        for (size_t y = 0; y < altura; ++y) {
            for (size_t x = 0; x < largura; ++x) {
                int pixel = (grade[y][x] == 1) ? 0 : 254;
                arquivo_pgm << pixel;
                if (x < largura - 1) {
                    arquivo_pgm << " ";
                }
            }
            arquivo_pgm << "\n";
        }

        arquivo_pgm.close();
        return true;
    }

    // =========================================================================
    // GRAVAÇÃO DO ARQUIVO DE METADADOS (.YAML) COMPATÍVEL COM NAV2_MAP_SERVER
    // =========================================================================
    bool salvarYAML() {
        std::ofstream arquivo_yaml(caminho_yaml_, std::ios::out | std::ios::trunc);
        if (!arquivo_yaml.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Nao foi possivel criar o arquivo YAML: %s", caminho_yaml_.c_str());
            return false;
        }

        arquivo_yaml << std::fixed << std::setprecision(3);
        arquivo_yaml << "image: mapa_world_antonio.pgm\n";
        arquivo_yaml << "mode: trinary\n";
        arquivo_yaml << "resolution: " << resolucao_ << "\n";
        arquivo_yaml << "origin: [" << origem_x_ << ", " << origem_y_ << ", " << origem_yaw_ << "]\n";
        arquivo_yaml << "negate: 0\n";
        arquivo_yaml << "occupied_thresh: 0.65\n";
        arquivo_yaml << "free_thresh: 0.196\n";

        arquivo_yaml.close();
        return true;
    }
};

// =========================================================================
// FUNÇÃO PRINCIPAL (MAIN)
// =========================================================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    // Como a conversão é uma tarefa pontual (batch), instanciamos o nó para executar
    // o processamento no construtor e encerramos o ROS 2 logo em seguida.
    auto no = std::make_shared<WorldAntonioMapConverter>();
    rclcpp::shutdown();
    return 0;
}