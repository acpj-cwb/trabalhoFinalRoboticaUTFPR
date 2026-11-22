/**
 * Projeto: WorldAntonio
 * Descrição: Nó ROS 2 Humble para exploração autônoma do mundo AWS Bookstore
 *            utilizando Coverage-Based Frontier Exploration, Grade de Ocupação,
 *            Processo de Decisão de Markov (MDP), Balanceamento Exploration/Exploitation,
 *            Blacklist de fronteiras inalcançáveis e limite global de tempo.
 */

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <vector>
#include <cmath>
#include <fstream>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <random>
#include <algorithm>
#include <limits>
#include <map>
#include <utility>

// =========================================================================
// VARIÁVEIS GLOBAIS DE CONFIGURAÇÃO DE ENCERRAMENTO E TOLERÂNCIA
// =========================================================================
constexpr int TEMPO_MAXIMO_EXPLORACAO_MINUTOS = 60; // Prazo máximo de segurança (minutos)
constexpr int MAX_TENTATIVAS_FRONTEIRA = 2;        // Máximo de falhas antes de ir para a blacklist

// Estrutura que representa uma célula candidata de fronteira
struct Fronteira {
    int gx;                 // Coordenada X na grade
    int gy;                 // Coordenada Y na grade
    double wx;              // Coordenada X no mundo real (metros)
    double wy;              // Coordenada Y no mundo real (metros)
    int ganho_cobertura;    // Quantidade de células desconhecidas vizinhas (Cobertura)
    double utilidade_mdp;   // Valor calculado pelo Processo de Decisão de Markov
};

class WorldAntonioExplorer : public rclcpp::Node {
public:
    WorldAntonioExplorer() : Node("world_antonio_explorer") {
        // Registra o instante exato de início para controle do prazo máximo
        tempo_inicio_exploracao_ = std::chrono::steady_clock::now();

        // --- PARÂMETROS DO AMBIENTE E DO ROBÔ ---
        resolucao_ = 0.10;          // Cada célula representa 10 cm x 10 cm
        largura_grade_ = 250;       // 25.0 metros
        altura_grade_ = 250;        // 25.0 metros
        origem_x_ = -12.5;          // Canto inferior esquerdo X no mundo Gazebo
        origem_y_ = -12.5;          // Canto inferior esquerdo Y no mundo Gazebo

        // Raio físico do robô + margem de segurança (crucial para pernas de cadeiras e obstáculos baixos)
        raio_seguranca_robo_ = 0.26; // 26 cm de raio de proteção

        // Parâmetros do MDP e Exploration vs Exploitation
        fator_desconto_gamma_ = 0.90; // Fator de desconto do MDP para recompensas futuras
        epsilon_exploracao_ = 0.20;   // 20% Exploration / 80% Exploitation

        // Inicializa a grade interna: -1 = Desconhecido, 0 = Livre, 1 = Obstáculo
        grade_interna_.assign(largura_grade_ * altura_grade_, -1);
        // Grade inflada (C-Space) usada para verificar se o robô passa entre obstáculos
        grade_inflada_.assign(largura_grade_ * altura_grade_, 0);

        // Caminho dos arquivos na pasta do projeto
        std::string pasta_base = std::string(std::getenv("HOME")) + "/ros2_ws/src/WorldAntonio/output/";
        caminho_mapa_ = pasta_base + "mapa_world_antonio.txt";
        caminho_log_  = pasta_base + "log_exploracao.txt";

        // Abre o arquivo de LOG e registra a hora de início e os parâmetros configurados
        arquivo_log_.open(caminho_log_, std::ios::out | std::ios::trunc);
        registrarLog("INICIO DA EXPLORACAO - Sistema WorldAntonio iniciado. Prazo maximo: " +
                     std::to_string(TEMPO_MAXIMO_EXPLORACAO_MINUTOS) + " min | Limite tentativas/fronteira: " +
                     std::to_string(MAX_TENTATIVAS_FRONTEIRA) + ".");

        // --- COMUNICAÇÃO ROS 2 (Publishers e Subscribers) ---
        pub_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        sub_scan_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10, std::bind(&WorldAntonioExplorer::callbackLaser, this, std::placeholders::_1));

        sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10, std::bind(&WorldAntonioExplorer::callbackOdom, this, std::placeholders::_1));

        // Loop principal de controle e tomada de decisão a cada 200ms (5 Hz)
        timer_controle_ = this->create_wall_timer(
            std::chrono::milliseconds(200),
            std::bind(&WorldAntonioExplorer::cicloDecisaoMDP, this));

        // Inicializa gerador de números aleatórios para o Exploration/Exploitation
        std::random_device rd;
        gerador_aleatorio_ = std::mt19937(rd());

        RCLCPP_INFO(this->get_logger(), "No WorldAntonio iniciado! Blacklist ativa (max %d tentativas) e prazo de %d min.",
                    MAX_TENTATIVAS_FRONTEIRA, TEMPO_MAXIMO_EXPLORACAO_MINUTOS);
    }

    ~WorldAntonioExplorer() {
        // Garante que tudo seja finalizado caso o nó receba Ctrl+C (SIGINT) antes do prazo
        if (!exploracao_encerrada_) {
            finalizarExploracao("No encerrado manualmente pelo usuario (SIGINT).");
        }
    }

private:
    // --- CONTROLE DE TEMPO E ENCERRAMENTO ---
    std::chrono::steady_clock::time_point tempo_inicio_exploracao_;
    bool exploracao_encerrada_ = false;

    // --- VARIÁVEIS DE ESTADO DO ROBÔ ---
    double robo_x_ = 0.0;
    double robo_y_ = 0.0;
    double robo_yaw_ = 0.0;
    bool odom_recebida_ = false;
    bool scan_recebido_ = false;

    // Leituras de proximidade frontal para desvio reativo de emergência
    double dist_frente_ = 10.0;
    double dist_esquerda_ = 10.0;
    double dist_direita_ = 10.0;
    bool em_desvio_ = false;

    // --- VARIÁVEIS DA GRADE (MAPA) ---
    double resolucao_;
    int largura_grade_;
    int altura_grade_;
    double origem_x_;
    double origem_y_;
    double raio_seguranca_robo_;
    std::vector<int> grade_interna_; // -1: desconhecido, 0: livre, 1: obstáculo
    std::vector<int> grade_inflada_; // 0: navegável pelo corpo do robô, 1: bloqueado

    // --- VARIÁVEIS DO MDP E BLACKLIST ---
    double fator_desconto_gamma_;
    double epsilon_exploracao_;
    bool tem_objetivo_ = false;
    double objetivo_x_ = 0.0;
    double objetivo_y_ = 0.0;
    int objetivo_gx_ = -1;
    int objetivo_gy_ = -1;
    int ciclos_no_mesmo_objetivo_ = 0;
    std::mt19937 gerador_aleatorio_;

    // Mapa que armazena quantas vezes cada célula (gx, gy) falhou em ser alcançada
    std::map<std::pair<int, int>, int> tentativas_fronteira_;

    // --- ARQUIVOS E ROS 2 ---
    std::string caminho_mapa_;
    std::string caminho_log_;
    std::ofstream arquivo_log_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_vel_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::TimerBase::SharedPtr timer_controle_;

    // =========================================================================
    // GERENCIAMENTO DA BLACKLIST DE FRONTEIRAS INALCANÇÁVEIS
    // =========================================================================
    void registrarFalhaObjetivoAtual(const std::string& motivo_falha) {
        if (!tem_objetivo_ || objetivo_gx_ < 0 || objetivo_gy_ < 0) return;

        // Incrementa a contagem de falhas na célula alvo e em uma pequena vizinhança (raio 3 células = 30cm)
        // para evitar que o robô selecione uma célula vizinha exatamente no mesmo gargalo.
        int raio_penalidade = 3;
        int tentativas_no_centro = 0;

        for (int dy = -raio_penalidade; dy <= raio_penalidade; ++dy) {
            for (int dx = -raio_penalidade; dx <= raio_penalidade; ++dx) {
                int nx = objetivo_gx_ + dx;
                int ny = objetivo_gy_ + dy;
                if (nx >= 0 && nx < largura_grade_ && ny >= 0 && ny < altura_grade_) {
                    auto chave = std::make_pair(nx, ny);
                    tentativas_fronteira_[chave]++;
                    if (dx == 0 && dy == 0) {
                        tentativas_no_centro = tentativas_fronteira_[chave];
                    }
                }
            }
        }

        if (tentativas_no_centro >= MAX_TENTATIVAS_FRONTEIRA) {
            RCLCPP_WARN(this->get_logger(),
                        "[BLACKLIST] Fronteira (%.2f, %.2f) bloqueada apos %d falhas (%s).",
                        objetivo_x_, objetivo_y_, tentativas_no_centro, motivo_falha.c_str());
            registrarLog("BLACKLIST: Fronteira (" + std::to_string(objetivo_x_) + ", " +
                         std::to_string(objetivo_y_) + ") descartada permanentemente apos " +
                         std::to_string(tentativas_no_centro) + " tentativas (" + motivo_falha + ").");
        } else {
            RCLCPP_INFO(this->get_logger(),
                        "[MDP] Falha %d/%d ao alcancar fronteira (%.2f, %.2f) (%s).",
                        tentativas_no_centro, MAX_TENTATIVAS_FRONTEIRA,
                        objetivo_x_, objetivo_y_, motivo_falha.c_str());
        }

        tem_objetivo_ = false;
    }

    bool estaNaBlacklist(int gx, int gy) const {
        auto it = tentativas_fronteira_.find(std::make_pair(gx, gy));
        if (it != tentativas_fronteira_.end()) {
            return it->second >= MAX_TENTATIVAS_FRONTEIRA;
        }
        return false;
    }

    // =========================================================================
    // PROCEDIMENTO DE ENCERRAMENTO SEGURO (Para robô, salva mapa, fecha log)
    // =========================================================================
    void finalizarExploracao(const std::string& motivo) {
        if (exploracao_encerrada_) return;
        exploracao_encerrada_ = true;

        // 1. Cancela o timer para interromper qualquer decisão ou comando pendente
        if (timer_controle_) {
            timer_controle_->cancel();
        }

        // 2. Para imediatamente os motores do robô
        pararRobo();

        // 3. Grava o estado final do mapa binário em texto plano
        salvarMapaTexto();

        // 4. Registra o encerramento no LOG e fecha o arquivo
        registrarLog("FIM DA EXPLORACAO - " + motivo);
        if (arquivo_log_.is_open()) {
            arquivo_log_.close();
        }

        RCLCPP_INFO(this->get_logger(), "Encerramento concluido (%s). Mapa salvo em: %s",
                    motivo.c_str(), caminho_mapa_.c_str());

        // 5. Finaliza a execução do ROS 2
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
    }

    // =========================================================================
    // FUNÇÃO DE LOG COM DATA E HORA (Requisito 5)
    // =========================================================================
    std::string obterTimestampAtual() {
        auto agora = std::chrono::system_clock::now();
        std::time_t tempo_c = std::chrono::system_clock::to_time_t(agora);
        std::stringstream ss;
        ss << std::put_time(std::localtime(&tempo_c), "%Y-%m-%d %H:%M:%S");
        return ss.str();
    }

    void registrarLog(const std::string& mensagem) {
        if (arquivo_log_.is_open()) {
            arquivo_log_ << "[" << obterTimestampAtual() << "] " << mensagem << std::endl;
            arquivo_log_.flush(); // Garante gravação imediata em disco
        }
    }

    // =========================================================================
    // CONVERSÃO DE COORDENADAS MUNDO <-> GRADE
    // =========================================================================
    bool mundoParaGrade(double wx, double wy, int& gx, int& gy) {
        gx = static_cast<int>(std::floor((wx - origem_x_) / resolucao_));
        gy = static_cast<int>(std::floor((wy - origem_y_) / resolucao_));
        return (gx >= 0 && gx < largura_grade_ && gy >= 0 && gy < altura_grade_);
    }

    void gradeParaMundo(int gx, int gy, double& wx, double& wy) {
        wx = origem_x_ + (gx + 0.5) * resolucao_;
        wy = origem_y_ + (gy + 0.5) * resolucao_;
    }

    int indiceGrade(int gx, int gy) {
        return gy * largura_grade_ + gx;
    }

    // =========================================================================
    // CALLBACK DE ODOMETRIA: Atualiza posição (X, Y) e orientação (Yaw) do robô
    // =========================================================================
    void callbackOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
        if (exploracao_encerrada_) return;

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

        odom_recebida_ = true;
    }

    // =========================================================================
    // CALLBACK DO LASER (LiDAR): Atualiza o mapa e verifica obstáculos próximos
    // =========================================================================
    void callbackLaser(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        if (!odom_recebida_ || exploracao_encerrada_) return;

        dist_frente_ = 10.0;
        dist_esquerda_ = 10.0;
        dist_direita_ = 10.0;

        int num_raios = msg->ranges.size();
        for (int i = 0; i < num_raios; ++i) {
            float distancia = msg->ranges[i];
            double angulo_relativo = msg->angle_min + i * msg->angle_increment;

            while (angulo_relativo > M_PI) angulo_relativo -= 2.0 * M_PI;
            while (angulo_relativo < -M_PI) angulo_relativo += 2.0 * M_PI;

            bool atingiu_obstaculo = std::isfinite(distancia) &&
                                     distancia >= msg->range_min &&
                                     distancia <= msg->range_max;

            double alcance_efetivo = atingiu_obstaculo ? distancia : msg->range_max;

            if (atingiu_obstaculo) {
                if (std::abs(angulo_relativo) < 0.45) {
                    dist_frente_ = std::min(dist_frente_, static_cast<double>(distancia));
                } else if (angulo_relativo >= 0.45 && angulo_relativo < 1.3) {
                    dist_esquerda_ = std::min(dist_esquerda_, static_cast<double>(distancia));
                } else if (angulo_relativo <= -0.45 && angulo_relativo > -1.3) {
                    dist_direita_ = std::min(dist_direita_, static_cast<double>(distancia));
                }
            }

            double angulo_global = robo_yaw_ + angulo_relativo;
            double passo = resolucao_ * 0.5;

            for (double d = 0.0; d < alcance_efetivo; d += passo) {
                double px = robo_x_ + d * std::cos(angulo_global);
                double py = robo_y_ + d * std::sin(angulo_global);
                int gx, gy;
                if (mundoParaGrade(px, py, gx, gy)) {
                    int idx = indiceGrade(gx, gy);
                    if (grade_interna_[idx] != 1) {
                        grade_interna_[idx] = 0;
                    }
                }
            }

            if (atingiu_obstaculo) {
                double ox = robo_x_ + distancia * std::cos(angulo_global);
                double oy = robo_y_ + distancia * std::sin(angulo_global);
                int gx, gy;
                if (mundoParaGrade(ox, oy, gx, gy)) {
                    grade_interna_[indiceGrade(gx, gy)] = 1;
                }
            }
        }

        atualizarGradeInflada();
        scan_recebido_ = true;
    }

    // =========================================================================
    // INFLAÇÃO DE OBSTÁCULOS (Pernas de Cadeiras e Largura do Robô)
    // =========================================================================
    void atualizarGradeInflada() {
        std::fill(grade_inflada_.begin(), grade_inflada_.end(), 0);
        int raio_celulas = static_cast<int>(std::ceil(raio_seguranca_robo_ / resolucao_));

        for (int y = 0; y < altura_grade_; ++y) {
            for (int x = 0; x < largura_grade_; ++x) {
                if (grade_interna_[indiceGrade(x, y)] == 1) {
                    for (int dy = -raio_celulas; dy <= raio_celulas; ++dy) {
                        for (int dx = -raio_celulas; dx <= raio_celulas; ++dx) {
                            if (dx * dx + dy * dy <= raio_celulas * raio_celulas) {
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
    }

    // =========================================================================
    // VERIFICAÇÃO DE PASSAGEM LIVRE ENTRE DOIS OBSTÁCULOS
    // =========================================================================
    bool caminhoEhNavegavel(double dest_x, double dest_y) {
        double dx = dest_x - robo_x_;
        double dy = dest_y - robo_y_;
        double dist = std::hypot(dx, dy);
        int passos = static_cast<int>(dist / (resolucao_ * 0.5));

        for (int i = 1; i <= passos; ++i) {
            double t = static_cast<double>(i) / passos;
            double px = robo_x_ + t * dx;
            double py = robo_y_ + t * dy;
            int gx, gy;
            if (mundoParaGrade(px, py, gx, gy)) {
                if (grade_inflada_[indiceGrade(gx, gy)] == 1) {
                    return false;
                }
            }
        }
        return true;
    }

    // =========================================================================
    // DETECÇÃO DE FRONTEIRAS E AVALIAÇÃO POR MDP (Ignorando a Blacklist)
    // =========================================================================
    std::vector<Fronteira> detectarFronteirasMDP() {
        std::vector<Fronteira> fronteiras;

        for (int y = 2; y < altura_grade_ - 2; ++y) {
            for (int x = 2; x < largura_grade_ - 2; ++x) {
                // Ignora imediatamente células que atingiram o limite de falhas na Blacklist
                if (estaNaBlacklist(x, y)) {
                    continue;
                }

                int idx = indiceGrade(x, y);

                if (grade_interna_[idx] == 0 && grade_inflada_[idx] == 0) {
                    int desconhecidos_vizinhos = 0;

                    for (int dy = -2; dy <= 2; ++dy) {
                        for (int dx = -2; dx <= 2; ++dx) {
                            if (grade_interna_[indiceGrade(x + dx, y + dy)] == -1) {
                                desconhecidos_vizinhos++;
                            }
                        }
                    }

                    if (desconhecidos_vizinhos >= 3) {
                        Fronteira f;
                        f.gx = x;
                        f.gy = y;
                        gradeParaMundo(x, y, f.wx, f.wy);
                        f.ganho_cobertura = desconhecidos_vizinhos;

                        double dist = std::hypot(f.wx - robo_x_, f.wy - robo_y_);
                        if (dist > 0.40) {
                            double passos_estimados = dist / resolucao_;
                            double recompensa = static_cast<double>(f.ganho_cobertura) * 10.0;
                            double custo_deslocamento = dist * 2.5;
                            f.utilidade_mdp = (recompensa * std::pow(fator_desconto_gamma_, passos_estimados * 0.1)) - custo_deslocamento;

                            fronteiras.push_back(f);
                        }
                    }
                }
            }
        }
        return fronteiras;
    }

    // =========================================================================
    // TOMADA DE DECISÃO: MDP + BALANCING EXPLORATION AND EXPLOITATION
    // =========================================================================
    bool selecionarProximaFronteira() {
        std::vector<Fronteira> fronteiras = detectarFronteirasMDP();
        if (fronteiras.empty()) {
            return false; // Nenhuma fronteira válida (todas cobertas ou na blacklist)
        }

        std::sort(fronteiras.begin(), fronteiras.end(), [](const Fronteira& a, const Fronteira& b) {
            return a.utilidade_mdp > b.utilidade_mdp;
        });

        std::vector<Fronteira> navegaveis;
        for (const auto& f : fronteiras) {
            if (caminhoEhNavegavel(f.wx, f.wy)) {
                navegaveis.push_back(f);
            }
        }

        const auto& candidatas = navegaveis.empty() ? fronteiras : navegaveis;

        std::uniform_real_distribution<double> dist_prob(0.0, 1.0);
        double sorteio = dist_prob(gerador_aleatorio_);

        Fronteira escolhida;
        if (sorteio < epsilon_exploracao_ && candidatas.size() > 1) {
            std::uniform_int_distribution<size_t> dist_idx(0, candidatas.size() - 1);
            escolhida = candidatas[dist_idx(gerador_aleatorio_)];
            RCLCPP_INFO(this->get_logger(), "[MDP - EXPLORATION] Novo alvo distante: (%.2f, %.2f)", escolhida.wx, escolhida.wy);
        } else {
            escolhida = candidatas.front();
            RCLCPP_INFO(this->get_logger(), "[MDP - EXPLOITATION] Melhor alvo de cobertura: (%.2f, %.2f) | Utilidade: %.2f",
                        escolhida.wx, escolhida.wy, escolhida.utilidade_mdp);
        }

        objetivo_x_ = escolhida.wx;
        objetivo_y_ = escolhida.wy;
        objetivo_gx_ = escolhida.gx;
        objetivo_gy_ = escolhida.gy;
        tem_objetivo_ = true;
        ciclos_no_mesmo_objetivo_ = 0;
        return true;
    }

    // =========================================================================
    // CICLO PRINCIPAL DE NAVEGAÇÃO, VERIFICAÇÃO DE PRAZO E CONTROLE
    // =========================================================================
    void cicloDecisaoMDP() {
        if (exploracao_encerrada_) return;

        // 0. VERIFICAÇÃO DO PRAZO LIMITE GLOBAL
        auto agora = std::chrono::steady_clock::now();
        auto tempo_decorrido_min = std::chrono::duration_cast<std::chrono::minutes>(agora - tempo_inicio_exploracao_).count();

        if (tempo_decorrido_min >= TEMPO_MAXIMO_EXPLORACAO_MINUTOS) {
            finalizarExploracao("Prazo maximo de " + std::to_string(TEMPO_MAXIMO_EXPLORACAO_MINUTOS) +
                                " minutos atingido (mapeamento parcial salvo).");
            return;
        }

        if (!odom_recebida_ || !scan_recebido_) return;

        geometry_msgs::msg::Twist cmd;

        // 1. VERIFICAÇÃO DE SEGURANÇA E DESVIO DE OBSTÁCULOS
        if (dist_frente_ < 0.45) {
            cmd.linear.x = 0.0;

            if (dist_esquerda_ >= dist_direita_) {
                cmd.angular.z = 0.6;
                if (!em_desvio_) {
                    registrarLog("DESVIO DE OBSTACULO: Obstaculo detectado a " + std::to_string(dist_frente_) +
                                 "m. Decisao: Girar para ESQUERDA na posicao (" +
                                 std::to_string(robo_x_) + ", " + std::to_string(robo_y_) + ").");
                    em_desvio_ = true;
                }
            } else {
                cmd.angular.z = -0.6;
                if (!em_desvio_) {
                    registrarLog("DESVIO DE OBSTACULO: Obstaculo detectado a " + std::to_string(dist_frente_) +
                                 "m. Decisao: Girar para DIREITA na posicao (" +
                                 std::to_string(robo_x_) + ", " + std::to_string(robo_y_) + ").");
                    em_desvio_ = true;
                }
            }

            // Se havia um objetivo ativo e o caminho foi bloqueado por um obstáculo, contabiliza falha
            if (tem_objetivo_) {
                registrarFalhaObjetivoAtual("caminho bloqueado por obstaculo");
            }

            pub_vel_->publish(cmd);
            return;
        } else {
            em_desvio_ = false;
        }

        // 2. SELEÇÃO DE FRONTEIRA VIA MDP
        ciclos_no_mesmo_objetivo_++;
        double dist_objetivo = std::hypot(objetivo_x_ - robo_x_, objetivo_y_ - robo_y_);

        // Verifica se excedeu o tempo limite (75 ciclos * 200ms = 15 segundos) para atingir a meta atual
        if (tem_objetivo_ && ciclos_no_mesmo_objetivo_ > 75) {
            registrarFalhaObjetivoAtual("tempo limite excedido para alcancar o alvo");
        }

        // Reavalia o MDP se não tem objetivo ou se chegou com sucesso (< 0.30m)
        if (!tem_objetivo_ || dist_objetivo < 0.30) {
            salvarMapaTexto();

            if (!selecionarProximaFronteira()) {
                finalizarExploracao("Todas as fronteiras acessiveis foram cobertas (restantes na blacklist).");
                return;
            }
        }

        // 3. CONTROLE PROPORCIONAL PARA IR ATÉ A FRONTEIRA ESCOLHIDA
        double angulo_desejado = std::atan2(objetivo_y_ - robo_y_, objetivo_x_ - robo_x_);
        double erro_angular = angulo_desejado - robo_yaw_;

        while (erro_angular > M_PI) erro_angular -= 2.0 * M_PI;
        while (erro_angular < -M_PI) erro_angular += 2.0 * M_PI;

        if (std::abs(erro_angular) > 0.45) {
            cmd.linear.x = 0.05;
            cmd.angular.z = (erro_angular > 0) ? 0.5 : -0.5;
        } else {
            cmd.linear.x = 0.22;
            cmd.angular.z = 1.2 * erro_angular;
        }

        pub_vel_->publish(cmd);
    }

    // =========================================================================
    // PARAR O ROBÔ COM SEGURANÇA
    // =========================================================================
    void pararRobo() {
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = 0.0;
        cmd.angular.z = 0.0;
        if (pub_vel_) {
            pub_vel_->publish(cmd);
        }
    }

    // =========================================================================
    // GRAVAÇÃO DO MAPA BINÁRIO EM TEXTO PLANO (0 = Livre, 1 = Obstáculo)
    // =========================================================================
    void salvarMapaTexto() {
        std::ofstream arquivo_mapa(caminho_mapa_, std::ios::out | std::ios::trunc);
        if (!arquivo_mapa.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Erro ao abrir arquivo de mapa: %s", caminho_mapa_.c_str());
            return;
        }

        for (int y = altura_grade_ - 1; y >= 0; --y) {
            for (int x = 0; x < largura_grade_; ++x) {
                int valor = grade_interna_[indiceGrade(x, y)];
                int bit_saida = (valor == 1) ? 1 : 0;
                arquivo_mapa << bit_saida;
                if (x < largura_grade_ - 1) {
                    arquivo_mapa << " ";
                }
            }
            arquivo_mapa << "\n";
        }
        arquivo_mapa.close();
    }
};

// =========================================================================
// FUNÇÃO PRINCIPAL (MAIN)
// =========================================================================
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto no = std::make_shared<WorldAntonioExplorer>();
    rclcpp::spin(no);
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return 0;
}