/**
 * Projeto: WorldAntonio
 * Arquivo: waypoint_navigator_node.cpp
 * Descrição: Nó ROS 2 Humble em C++17 que lê mapa_world_antonio.txt (inflando
 *            obstáculos, quinas e pernas de cadeiras), planeja rotas via A*
 *            entre as coordenadas de coordenadas_livres.txt, faz desvio reativo
 *            via /scan com cone frontal ampliado, recua em quinas muito próximas,
 *            recupera-se automaticamente se travar sem sair do lugar e, ao chegar,
 *            aguarda parado e gira 360 graus.
 */

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <algorithm>
#include <cctype>
#include <queue>
#include <limits>

// =========================================================================
// VARIÁVEIS DE CONFIGURAÇÃO DE NAVEGAÇÃO, QUINAS, ANTI-TRAVAMENTO E CHEGADA
// =========================================================================
constexpr double TEMPO_ESPERA_DESTINO_SEGUNDOS = 10.0; // Tempo parado em cima da coordenada
constexpr double ANGULO_GIRO_CHEGADA_RAD = 2.0 * M_PI;   // 360 graus em radianos
constexpr double DISTANCIA_SEGURANCA_FRONTAL_M = 0.52; // Limiar de desvio frontal via /scan
constexpr double DISTANCIA_RECUO_QUINA_M = 0.25;       // Abaixo disso, recua para sair de quinas
constexpr double RAIO_SEGURANCA_ROBO_M = 0.30;         // Raio de inflação na grade A*

constexpr double ANGULO_CONE_FRONTAL_RAD = 0.65;       // Cone frontal ampliado (~+-37.2 graus)
constexpr int CICLOS_JANELA_TRAVAMENTO = 50;           // 50 ciclos * 100 ms = 5.0 segundos
constexpr double DESLOCAMENTO_MINIMO_TRAVAMENTO_M = 0.05; // Menos de 5 cm em 5s = travado

struct Coordenada2D {
    double x;
    double y;
};

struct NoAStar {
    int x;
    int y;
    double f; // f = g + h

    bool operator>(const NoAStar& outro) const {
        return f > outro.f;
    }
};

enum class EstadoNavegacao {
    INDO_PARA_ALVO,
    RECUPERANDO_TRAVAMENTO,
    AGUARDANDO_PARADO,
    GIRANDO_360,
    CONCLUIDO
};

class WorldAntonioWaypointNavigator : public rclcpp::Node {
public:
    WorldAntonioWaypointNavigator() : Node("world_antonio_waypoint_navigator") {
        // Parâmetros configurados nas variáveis
        tempo_espera_segundos_ = TEMPO_ESPERA_DESTINO_SEGUNDOS;
        angulo_giro_rad_ = ANGULO_GIRO_CHEGADA_RAD;
        distancia_seguranca_m_ = DISTANCIA_SEGURANCA_FRONTAL_M;
        distancia_recuo_quina_m_ = DISTANCIA_RECUO_QUINA_M;
        raio_seguranca_robo_ = RAIO_SEGURANCA_ROBO_M;
        angulo_cone_frontal_rad_ = ANGULO_CONE_FRONTAL_RAD;

        // Parâmetros da grade (mesmos do explorer_node.cpp)
        resolucao_ = 0.10;
        largura_grade_ = 250;
        altura_grade_ = 250;
        origem_x_ = -12.5;
        origem_y_ = -12.5;

        grade_mapa_.assign(largura_grade_ * altura_grade_, 0);
        grade_inflada_.assign(largura_grade_ * altura_grade_, 0);

        std::string pasta_base = std::string(std::getenv("HOME")) + "/ros2_ws/src/WorldAntonio/output/";
        caminho_mapa_ = pasta_base + "mapa_world_antonio.txt";
        caminho_coordenadas_ = pasta_base + "coordenadas_livres.txt";

        bool mapa_ok = carregarEInflarMapa(caminho_mapa_);
        if (!mapa_ok) {
            RCLCPP_WARN(this->get_logger(),
                        "Mapa %s nao encontrado. A* operara em grade livre de fallback.",
                        caminho_mapa_.c_str());
        } else {
            RCLCPP_INFO(this->get_logger(),
                        "Mapa carregado e inflado (raio %.2f m) de %s",
                        raio_seguranca_robo_, caminho_mapa_.c_str());
        }

        if (!carregarCoordenadas(caminho_coordenadas_)) {
            RCLCPP_ERROR(this->get_logger(), "Nao foi possivel carregar coordenadas de: %s",
                         caminho_coordenadas_.c_str());
            estado_atual_ = EstadoNavegacao::CONCLUIDO;
        } else {
            RCLCPP_INFO(this->get_logger(), "Carregadas %zu coordenadas de %s",
                        coordenadas_.size(), caminho_coordenadas_.c_str());
            RCLCPP_INFO(this->get_logger(),
                        "Espera: %.1f s | Giro: %.1f deg | Frente: %.2f m | Recuo quina: %.2f m",
                        tempo_espera_segundos_,
                        angulo_giro_rad_ * 180.0 / M_PI,
                        distancia_seguranca_m_,
                        distancia_recuo_quina_m_);
        }

        pub_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&WorldAntonioWaypointNavigator::callbackOdom, this, std::placeholders::_1));

        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, std::bind(&WorldAntonioWaypointNavigator::callbackLaser, this, std::placeholders::_1));

        // Loop de controle a 10 Hz (100 ms)
        timer_controle_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&WorldAntonioWaypointNavigator::cicloControle, this));
    }

    ~WorldAntonioWaypointNavigator() {
        pararRobo();
    }

private:
    // Parâmetros configurados
    double tempo_espera_segundos_;
    double angulo_giro_rad_;
    double distancia_seguranca_m_;
    double distancia_recuo_quina_m_;
    double raio_seguranca_robo_;
    double angulo_cone_frontal_rad_;

    // Parâmetros e grades do mapa
    double resolucao_;
    int largura_grade_;
    int altura_grade_;
    double origem_x_;
    double origem_y_;
    std::vector<int> grade_mapa_;    // 0 = livre, 1 = obstáculo original
    std::vector<int> grade_inflada_; // 0 = navegável, 1 = bloqueado (com margem e pernas de cadeira)

    // Arquivos e lista de waypoints
    std::string caminho_mapa_;
    std::string caminho_coordenadas_;
    std::vector<Coordenada2D> coordenadas_;
    size_t indice_alvo_ = 0;

    // Rota planejada pelo A* até o waypoint atual
    std::vector<Coordenada2D> rota_atual_;
    size_t indice_subponto_ = 0;
    bool rota_calculada_para_alvo_ = false;
    int ciclos_desviando_ = 0;
    int ciclos_recuando_quina_ = 0;

    // Controle de detecção e recuperação de travamento (anti-stuck)
    bool referencia_travamento_valida_ = false;
    double ref_travamento_x_ = 0.0;
    double ref_travamento_y_ = 0.0;
    int ciclos_janela_travamento_ = 0;
    int ciclos_recuperacao_ = 0;
    double direcao_giro_recuperacao_ = 0.65;

    // Estado atual do robô (Odometria)
    double robo_x_ = 0.0;
    double robo_y_ = 0.0;
    double robo_yaw_ = 0.0;
    double ultimo_yaw_ = 0.0;
    bool odom_recebida_ = false;
    bool primeiro_yaw_giro_ = true;
    double angulo_acumulado_giro_ = 0.0;

    // Leituras do LiDAR (/scan) para desvio reativo de obstáculos e quinas
    double dist_frente_ = 10.0;
    double dist_esquerda_ = 10.0;
    double dist_direita_ = 10.0;
    bool scan_recebido_ = false;
    bool desviando_obstaculo_ = false;

    EstadoNavegacao estado_atual_ = EstadoNavegacao::INDO_PARA_ALVO;
    std::chrono::steady_clock::time_point inicio_espera_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_vel_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::TimerBase::SharedPtr timer_controle_;

    // =========================================================================
    // CONVERSÃO DE COORDENADAS MUNDO <-> GRADE
    // Nota: mapa_world_antonio.txt é gravado de cima para baixo (linha 0 = topo).
    // =========================================================================
    bool mundoParaGrade(double wx, double wy, int& gx, int& gy) const {
        int col = static_cast<int>(std::floor((wx - origem_x_) / resolucao_));
        int wy_idx = static_cast<int>(std::floor((wy - origem_y_) / resolucao_));
        int linha = (altura_grade_ - 1) - wy_idx;

        if (col >= 0 && col < largura_grade_ && linha >= 0 && linha < altura_grade_) {
            gx = col;
            gy = linha;
            return true;
        }
        return false;
    }

    void gradeParaMundo(int gx, int gy, double& wx, double& wy) const {
        int wy_idx = (altura_grade_ - 1) - gy;
        wx = origem_x_ + (gx + 0.5) * resolucao_;
        wy = origem_y_ + (wy_idx + 0.5) * resolucao_;
    }

    int indiceGrade(int gx, int gy) const {
        return gy * largura_grade_ + gx;
    }

    // =========================================================================
    // NORMALIZA ÂNGULOS PARA O INTERVALO [-PI, +PI]
    // =========================================================================
    double normalizarAngulo(double angulo) {
        while (angulo > M_PI) angulo -= 2.0 * M_PI;
        while (angulo < -M_PI) angulo += 2.0 * M_PI;
        return angulo;
    }

    // =========================================================================
    // REINICIA CONTADOR DE DETECÇÃO DE TRAVAMENTO
    // =========================================================================
    void resetarDetectorTravamento() {
        referencia_travamento_valida_ = true;
        ref_travamento_x_ = robo_x_;
        ref_travamento_y_ = robo_y_;
        ciclos_janela_travamento_ = 0;
    }

    // =========================================================================
    // LÊ mapa_world_antonio.txt E INFLA OBSTÁCULOS (QUINAS / PERNAS DE CADEIRA)
    // =========================================================================
    bool carregarEInflarMapa(const std::string& caminho) {
        std::ifstream arquivo(caminho);
        if (!arquivo.is_open()) {
            return false;
        }

        std::vector<std::vector<int>> linhas;
        std::string linha_str;
        while (std::getline(arquivo, linha_str)) {
            if (linha_str.empty()) continue;
            std::istringstream iss(linha_str);
            std::vector<int> valores;
            int v;
            while (iss >> v) {
                valores.push_back((v == 1) ? 1 : 0);
            }
            if (!valores.empty()) {
                linhas.push_back(valores);
            }
        }
        arquivo.close();

        if (linhas.empty() || linhas[0].empty()) {
            return false;
        }

        altura_grade_ = static_cast<int>(linhas.size());
        largura_grade_ = static_cast<int>(linhas[0].size());
        grade_mapa_.assign(largura_grade_ * altura_grade_, 0);
        grade_inflada_.assign(largura_grade_ * altura_grade_, 0);

        for (int y = 0; y < altura_grade_; ++y) {
            for (int x = 0; x < largura_grade_; ++x) {
                if (x < static_cast<int>(linhas[y].size())) {
                    grade_mapa_[indiceGrade(x, y)] = linhas[y][x];
                }
            }
        }

        // Dilatação circular pelo raio de segurança do robô
        int raio_cel = static_cast<int>(std::ceil(raio_seguranca_robo_ / resolucao_));
        for (int y = 0; y < altura_grade_; ++y) {
            for (int x = 0; x < largura_grade_; ++x) {
                if (grade_mapa_[indiceGrade(x, y)] == 1) {
                    for (int dy = -raio_cel; dy <= raio_cel; ++dy) {
                        for (int dx = -raio_cel; dx <= raio_cel; ++dx) {
                            if (dx * dx + dy * dy <= raio_cel * raio_cel) {
                                int nx = x + dx;
                                int ny = y + dy;
                                if (nx >= 0 && nx < largura_grade_ && ny >= 0 && ny < altura_grade_) {
                                    grade_inflada_[indiceGrade(nx, ny)] = 1;
                                }
                            }
                        }
                    }
                }
            }
        }

        return true;
    }

    // =========================================================================
    // ENCONTRA A CÉLULA NAVEGÁVEL MAIS PRÓXIMA SE (gx, gy) ESTIVER BLOQUEADA
    // =========================================================================
    bool buscarCelulaNavegavelProxima(int& gx, int& gy) const {
        if (gx >= 0 && gx < largura_grade_ && gy >= 0 && gy < altura_grade_ &&
            grade_inflada_[indiceGrade(gx, gy)] == 0) {
            return true;
        }

        for (int raio = 1; raio <= 8; ++raio) {
            for (int dy = -raio; dy <= raio; ++dy) {
                for (int dx = -raio; dx <= raio; ++dx) {
                    int nx = gx + dx;
                    int ny = gy + dy;
                    if (nx >= 0 && nx < largura_grade_ && ny >= 0 && ny < altura_grade_ &&
                        grade_inflada_[indiceGrade(nx, ny)] == 0) {
                        gx = nx;
                        gy = ny;
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // =========================================================================
    // PLANEJAMENTO DE ROTA COM ALGORITMO A* NA GRADE INFLADA
    // =========================================================================
    std::vector<Coordenada2D> planejarRotaAStar(double start_x, double start_y,
                                                double goal_x, double goal_y) const {
        std::vector<Coordenada2D> caminho_mundo;

        int sx, sy, gx, gy;
        if (!mundoParaGrade(start_x, start_y, sx, sy) ||
            !mundoParaGrade(goal_x, goal_y, gx, gy)) {
            caminho_mundo.push_back({goal_x, goal_y});
            return caminho_mundo;
        }

        if (!buscarCelulaNavegavelProxima(sx, sy) || !buscarCelulaNavegavelProxima(gx, gy)) {
            caminho_mundo.push_back({goal_x, goal_y});
            return caminho_mundo;
        }

        const int total = largura_grade_ * altura_grade_;
        const double INF = std::numeric_limits<double>::infinity();

        std::vector<double> g_score(total, INF);
        std::vector<int> veio_de(total, -1);
        std::vector<bool> fechado(total, false);
        std::priority_queue<NoAStar, std::vector<NoAStar>, std::greater<NoAStar>> aberta;

        auto heuristica = [](int x1, int y1, int x2, int y2) {
            return std::hypot(static_cast<double>(x2 - x1), static_cast<double>(y2 - y1));
        };

        int idx_inicio = indiceGrade(sx, sy);
        int idx_fim = indiceGrade(gx, gy);

        g_score[idx_inicio] = 0.0;
        aberta.push({sx, sy, heuristica(sx, sy, gx, gy)});

        const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
        const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
        const double custo_passo[8] = {1.0, 1.0, 1.0, 1.0, M_SQRT2, M_SQRT2, M_SQRT2, M_SQRT2};

        bool achou = false;
        while (!aberta.empty()) {
            NoAStar atual = aberta.top();
            aberta.pop();

            int idx_atual = indiceGrade(atual.x, atual.y);
            if (fechado[idx_atual]) continue;
            fechado[idx_atual] = true;

            if (atual.x == gx && atual.y == gy) {
                achou = true;
                break;
            }

            for (int i = 0; i < 8; ++i) {
                int nx = atual.x + dx[i];
                int ny = atual.y + dy[i];

                if (nx < 0 || nx >= largura_grade_ || ny < 0 || ny >= altura_grade_) {
                    continue;
                }

                int idx_viz = indiceGrade(nx, ny);
                if (fechado[idx_viz] || grade_inflada_[idx_viz] == 1) {
                    continue;
                }

                if (dx[i] != 0 && dy[i] != 0) {
                    if (grade_inflada_[indiceGrade(atual.x + dx[i], atual.y)] == 1 ||
                        grade_inflada_[indiceGrade(atual.x, atual.y + dy[i])] == 1) {
                        continue;
                    }
                }

                double tentativa_g = g_score[idx_atual] + custo_passo[i];
                if (tentativa_g < g_score[idx_viz]) {
                    veio_de[idx_viz] = idx_atual;
                    g_score[idx_viz] = tentativa_g;
                    double f_viz = tentativa_g + heuristica(nx, ny, gx, gy);
                    aberta.push({nx, ny, f_viz});
                }
            }
        }

        if (!achou) {
            caminho_mundo.push_back({goal_x, goal_y});
            return caminho_mundo;
        }

        std::vector<Coordenada2D> reverso;
        int curr = idx_fim;
        while (curr != -1 && curr != idx_inicio) {
            int cy = curr / largura_grade_;
            int cx = curr % largura_grade_;
            double wx, wy;
            gradeParaMundo(cx, cy, wx, wy);
            reverso.push_back({wx, wy});
            curr = veio_de[curr];
        }
        std::reverse(reverso.begin(), reverso.end());

        for (size_t i = 0; i < reverso.size(); i += 4) {
            caminho_mundo.push_back(reverso[i]);
        }
        caminho_mundo.push_back({goal_x, goal_y});

        return caminho_mundo;
    }

    // =========================================================================
    // LÊ O ARQUIVO EM FORMATO DE LISTA: [ [x, y], [x, y], ... ]
    // =========================================================================
    bool carregarCoordenadas(const std::string& caminho) {
        std::ifstream arquivo(caminho);
        if (!arquivo.is_open()) {
            return false;
        }

        std::stringstream buffer;
        buffer << arquivo.rdbuf();
        std::string conteudo = buffer.str();
        arquivo.close();

        std::string limpa;
        for (char c : conteudo) {
            if (std::isdigit(static_cast<unsigned char>(c)) ||
                c == '-' || c == '+' || c == '.' || c == ',') {
                limpa.push_back(c);
            } else {
                limpa.push_back(' ');
            }
        }

        std::replace(limpa.begin(), limpa.end(), ',', ' ');
        std::istringstream iss(limpa);

        double x, y;
        while (iss >> x >> y) {
            if (std::isfinite(x) && std::isfinite(y)) {
                coordenadas_.push_back({x, y});
            }
        }

        return !coordenadas_.empty();
    }

    // =========================================================================
    // CALLBACK DE ODOMETRIA
    // =========================================================================
    void callbackOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
        robo_x_ = msg->pose.pose.position.x;
        robo_y_ = msg->pose.pose.position.y;

        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, robo_yaw_);

        if (estado_atual_ == EstadoNavegacao::GIRANDO_360) {
            if (primeiro_yaw_giro_) {
                ultimo_yaw_ = robo_yaw_;
                primeiro_yaw_giro_ = false;
            } else {
                double delta = std::abs(normalizarAngulo(robo_yaw_ - ultimo_yaw_));
                angulo_acumulado_giro_ += delta;
                ultimo_yaw_ = robo_yaw_;
            }
        }

        odom_recebida_ = true;
    }

    // =========================================================================
    // CALLBACK DO LASER (/scan): Cone frontal ampliado + setores laterais
    // =========================================================================
    void callbackLaser(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        double min_frente = 10.0;
        double min_esquerda = 10.0;
        double min_direita = 10.0;

        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            float r = msg->ranges[i];
            if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) {
                continue;
            }

            double angulo = normalizarAngulo(msg->angle_min + static_cast<double>(i) * msg->angle_increment);
            double dist = static_cast<double>(r);

            if (std::abs(angulo) < angulo_cone_frontal_rad_) {
                // Cone frontal ampliado para capturar quinas de mesas antecipadamente
                min_frente = std::min(min_frente, dist);
            } else if (angulo >= angulo_cone_frontal_rad_ && angulo < 1.45) {
                min_esquerda = std::min(min_esquerda, dist);
            } else if (angulo <= -angulo_cone_frontal_rad_ && angulo > -1.45) {
                min_direita = std::min(min_direita, dist);
            }
        }

        dist_frente_ = min_frente;
        dist_esquerda_ = min_esquerda;
        dist_direita_ = min_direita;
        scan_recebido_ = true;
    }

    // =========================================================================
    // CICLO PRINCIPAL: A*, RECUO EM QUINAS, ANTI-TRAVAMENTO, ESPERA E GIRO
    // =========================================================================
    void cicloControle() {
        if (estado_atual_ == EstadoNavegacao::CONCLUIDO) {
            pararRobo();
            return;
        }

        if (!odom_recebida_ || !scan_recebido_ || indice_alvo_ >= coordenadas_.size()) {
            return;
        }

        geometry_msgs::msg::Twist cmd;
        const Coordenada2D& alvo_final = coordenadas_[indice_alvo_];

        switch (estado_atual_) {
            case EstadoNavegacao::INDO_PARA_ALVO: {
                if (!referencia_travamento_valida_) {
                    resetarDetectorTravamento();
                }

                // Verifica se o robô está avançando sem sair do lugar (possível travamento em quina)
                ciclos_janela_travamento_++;
                if (ciclos_janela_travamento_ >= CICLOS_JANELA_TRAVAMENTO) {
                    double deslocamento = std::hypot(robo_x_ - ref_travamento_x_,
                                                     robo_y_ - ref_travamento_y_);
                    if (deslocamento < DESLOCAMENTO_MINIMO_TRAVAMENTO_M) {
                        RCLCPP_WARN(this->get_logger(),
                                    "Travamento detectado (%.2f m em %.1f s). Iniciando recuperacao automatica...",
                                    deslocamento, CICLOS_JANELA_TRAVAMENTO * 0.1);
                        direcao_giro_recuperacao_ = (dist_esquerda_ >= dist_direita_) ? 0.65 : -0.65;
                        ciclos_recuperacao_ = 0;
                        estado_atual_ = EstadoNavegacao::RECUPERANDO_TRAVAMENTO;
                        return;
                    }
                    resetarDetectorTravamento();
                }

                // Calcula a rota via A* na primeira vez que mira neste waypoint
                if (!rota_calculada_para_alvo_) {
                    rota_atual_ = planejarRotaAStar(robo_x_, robo_y_, alvo_final.x, alvo_final.y);
                    indice_subponto_ = 0;
                    rota_calculada_para_alvo_ = true;
                    ciclos_desviando_ = 0;
                    RCLCPP_INFO(this->get_logger(),
                                "Rota A* gerada para alvo [%zu/%zu] (%.2f, %.2f) com %zu sub-pontos.",
                                indice_alvo_ + 1, coordenadas_.size(),
                                alvo_final.x, alvo_final.y, rota_atual_.size());
                }

                double dist_alvo_final = std::hypot(alvo_final.x - robo_x_, alvo_final.y - robo_y_);

                // Chegou ao waypoint final da vez
                if (dist_alvo_final < 0.20) {
                    desviando_obstaculo_ = false;
                    rota_calculada_para_alvo_ = false;
                    referencia_travamento_valida_ = false;
                    pararRobo();
                    inicio_espera_ = std::chrono::steady_clock::now();
                    estado_atual_ = EstadoNavegacao::AGUARDANDO_PARADO;
                    RCLCPP_INFO(this->get_logger(),
                                "Chegou ao destino [%zu/%zu]: (%.2f, %.2f). Aguardando parado por %.1f s...",
                                indice_alvo_ + 1, coordenadas_.size(),
                                alvo_final.x, alvo_final.y, tempo_espera_segundos_);
                    return;
                }

                // Desvio reativo e recuo de segurança em quinas
                if (dist_frente_ < distancia_seguranca_m_) {
                    ciclos_desviando_++;

                    // Se muito próximo de uma quina/obstáculo, recua suavemente para abrir espaço
                    if (dist_frente_ < distancia_recuo_quina_m_ && ciclos_recuando_quina_ < 6) {
                        cmd.linear.x = -0.08;
                        cmd.angular.z = 0.0;
                        ciclos_recuando_quina_++;
                        if (ciclos_recuando_quina_ == 1) {
                            RCLCPP_INFO(this->get_logger(),
                                        "Quina muito proxima (%.2f m)! Recuando para ganhar folga.",
                                        dist_frente_);
                        }
                    } else {
                        cmd.linear.x = 0.0;
                        if (dist_esquerda_ >= dist_direita_) {
                            cmd.angular.z = 0.60;
                            if (!desviando_obstaculo_) {
                                RCLCPP_INFO(this->get_logger(),
                                            "Obstaculo/quina a %.2f m! Desviando para a ESQUERDA.",
                                            dist_frente_);
                                desviando_obstaculo_ = true;
                            }
                        } else {
                            cmd.angular.z = -0.60;
                            if (!desviando_obstaculo_) {
                                RCLCPP_INFO(this->get_logger(),
                                            "Obstaculo/quina a %.2f m! Desviando para a DIREITA.",
                                            dist_frente_);
                                desviando_obstaculo_ = true;
                            }
                        }
                    }

                    // Se desviar por 3 segundos (30 ciclos), recalcula rota A* da posição atual
                    if (ciclos_desviando_ >= 30) {
                        rota_calculada_para_alvo_ = false;
                        ciclos_desviando_ = 0;
                    }

                    pub_vel_->publish(cmd);
                    return;
                } else {
                    if (desviando_obstaculo_) {
                        RCLCPP_INFO(this->get_logger(),
                                    "Caminho frontal livre (%.2f m). Retomando rota A*.",
                                    dist_frente_);
                    }
                    desviando_obstaculo_ = false;
                    ciclos_desviando_ = 0;
                    ciclos_recuando_quina_ = 0;
                }

                // Seleciona o sub-ponto atual da rota A*
                while (indice_subponto_ + 1 < rota_atual_.size() &&
                       std::hypot(rota_atual_[indice_subponto_].x - robo_x_,
                                  rota_atual_[indice_subponto_].y - robo_y_) < 0.25) {
                    indice_subponto_++;
                }

                const Coordenada2D& ponto_guia = (indice_subponto_ < rota_atual_.size())
                                                   ? rota_atual_[indice_subponto_]
                                                   : alvo_final;

                double dx = ponto_guia.x - robo_x_;
                double dy = ponto_guia.y - robo_y_;
                double distancia = std::hypot(dx, dy);

                double angulo_desejado = std::atan2(dy, dx);
                double erro_angular = normalizarAngulo(angulo_desejado - robo_yaw_);

                if (std::abs(erro_angular) > 0.35) {
                    cmd.linear.x = 0.0;
                    cmd.angular.z = (erro_angular > 0.0) ? 0.55 : -0.55;
                } else {
                    cmd.linear.x = std::min(0.22, 0.5 * distancia);
                    cmd.angular.z = 1.2 * erro_angular;
                }

                pub_vel_->publish(cmd);
                break;
            }

            case EstadoNavegacao::RECUPERANDO_TRAVAMENTO: {
                // Ciclos 0..7 (~0.8s): recua para desencaixar da quina
                // Ciclos 8..19 (~1.2s): gira para o lado mais aberto
                ciclos_recuperacao_++;
                if (ciclos_recuperacao_ <= 8) {
                    cmd.linear.x = -0.09;
                    cmd.angular.z = 0.0;
                } else if (ciclos_recuperacao_ <= 20) {
                    cmd.linear.x = 0.0;
                    cmd.angular.z = direcao_giro_recuperacao_;
                } else {
                    pararRobo();
                    rota_calculada_para_alvo_ = false;
                    ciclos_desviando_ = 0;
                    ciclos_recuando_quina_ = 0;
                    resetarDetectorTravamento();
                    estado_atual_ = EstadoNavegacao::INDO_PARA_ALVO;
                    RCLCPP_INFO(this->get_logger(),
                                "Recuperacao concluida. Replanejando rota A*...");
                    return;
                }
                pub_vel_->publish(cmd);
                break;
            }

            case EstadoNavegacao::AGUARDANDO_PARADO: {
                pararRobo();
                auto agora = std::chrono::steady_clock::now();
                double decorrido = std::chrono::duration<double>(agora - inicio_espera_).count();

                if (decorrido >= tempo_espera_segundos_) {
                    angulo_acumulado_giro_ = 0.0;
                    primeiro_yaw_giro_ = true;
                    estado_atual_ = EstadoNavegacao::GIRANDO_360;
                    RCLCPP_INFO(this->get_logger(),
                                "Tempo de espera concluido. Girando %.1f graus para indicar chegada...",
                                angulo_giro_rad_ * 180.0 / M_PI);
                }
                break;
            }

            case EstadoNavegacao::GIRANDO_360: {
                if (angulo_acumulado_giro_ >= angulo_giro_rad_) {
                    pararRobo();
                    RCLCPP_INFO(this->get_logger(), "Giro concluido na coordenada (%.2f, %.2f)!",
                                alvo_final.x, alvo_final.y);

                    indice_alvo_++;
                    rota_calculada_para_alvo_ = false;
                    referencia_travamento_valida_ = false;

                    if (indice_alvo_ < coordenadas_.size()) {
                        estado_atual_ = EstadoNavegacao::INDO_PARA_ALVO;
                        RCLCPP_INFO(this->get_logger(),
                                    "Proximo destino [%zu/%zu]: (%.2f, %.2f)",
                                    indice_alvo_ + 1, coordenadas_.size(),
                                    coordenadas_[indice_alvo_].x, coordenadas_[indice_alvo_].y);
                    } else {
                        estado_atual_ = EstadoNavegacao::CONCLUIDO;
                        RCLCPP_INFO(this->get_logger(),
                                    "Todas as %zu coordenadas foram visitadas com sucesso!",
                                    coordenadas_.size());
                        rclcpp::shutdown();
                    }
                    return;
                }

                cmd.linear.x = 0.0;
                cmd.angular.z = 0.65;
                pub_vel_->publish(cmd);
                break;
            }

            case EstadoNavegacao::CONCLUIDO:
            default:
                pararRobo();
                break;
        }
    }

    // =========================================================================
    // ENVIA COMANDO DE PARADA COMPLETA AO ROBÔ
    // =========================================================================
    void pararRobo() {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        if (pub_vel_) {
            pub_vel_->publish(cmd);
        }
    }
};

// =========================================================================
// FUNÇÃO PRINCIPAL (MAIN)
// =========================================================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto no = std::make_shared<WorldAntonioWaypointNavigator>();
    rclcpp::spin(no);
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}