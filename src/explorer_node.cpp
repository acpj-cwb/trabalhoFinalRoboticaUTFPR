/**
 * Projeto: WorldAntonio
 * Descrição: Nó ROS 2 Humble para exploração autônoma do mundo AWS Bookstore
 *            utilizando Coverage-Based Frontier Exploration, Grade de Ocupação,
 *            Processo de Decisão de Markov (MDP) e Balanceamento Exploration/Exploitation.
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
        // --- PARÂMETROS DO AMBIENTE E DO ROBÔ ---
        // O mundo AWS Bookstore tem aproximadamente 20m x 20m.
        // Usaremos uma grade de 25m x 25m com resolução de 0.10m (250x250 células).
        resolucao_ = 0.10;          // Cada célula representa 10 cm x 10 cm
        largura_grade_ = 250;       // 25.0 metros
        altura_grade_ = 250;        // 25.0 metros
        origem_x_ = -12.5;          // Canto inferior esquerdo X no mundo Gazebo
        origem_y_ = -12.5;          // Canto inferior esquerdo Y no mundo Gazebo

        // Raio físico do robô + margem de segurança (crucial para pernas de cadeiras e obstáculos baixos)
        // Se duas pernas de cadeira estão a 45cm, inflar 25cm de cada lado fecha a passagem (25+25 > 45).
        raio_seguranca_robo_ = 0.26; // 26 cm de raio de proteção

        // Parâmetros do MDP e Exploration vs Exploitation
        fator_desconto_gamma_ = 0.90; // Fator de desconto do MDP para recompensas futuras
        epsilon_exploracao_ = 0.20;   // 20% de chance de explorar áreas distantes (Exploration)
                                      // 80% de chance de explotar a melhor fronteira próxima (Exploitation)

        // Inicializa a grade interna: -1 = Desconhecido, 0 = Livre, 1 = Obstáculo
        grade_interna_.assign(largura_grade_ * altura_grade_, -1);
        // Grade inflada (C-Space) usada para verificar se o robô passa entre obstáculos
        grade_inflada_.assign(largura_grade_ * altura_grade_, 0);

        // Caminho dos arquivos na pasta do projeto
        // Nota: Em execução, salva dentro da pasta output do diretório src/WorldAntonio
        std::string pasta_base = std::string(std::getenv("HOME")) + "/ros2_ws/src/WorldAntonio/output/";
        caminho_mapa_ = pasta_base + "mapa_world_antonio.txt";
        caminho_log_  = pasta_base + "log_exploracao.txt";

        // Abre o arquivo de LOG e registra a hora de início
        arquivo_log_.open(caminho_log_, std::ios::out | std::ios::trunc);
        registrarLog("INICIO DA EXPLORACAO - Sistema WorldAntonio iniciado.");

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

        RCLCPP_INFO(this->get_logger(), "No WorldAntonio iniciado! Aguardando dados de /odom e /scan...");
    }

    ~WorldAntonioExplorer() {
        pararRobo();
        salvarMapaTexto();
        registrarLog("FIM DA EXPLORACAO - No encerrado e mapa salvo.");
        if (arquivo_log_.is_open()) {
            arquivo_log_.close();
        }
    }

private:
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
    std::vector<int> grade_inflada_; // 0: navegável pelo corpo do robô, 1: bloqueado (inclui pernas de cadeira)

    // --- VARIÁVEIS DO MDP ---
    double fator_desconto_gamma_;
    double epsilon_exploracao_;
    bool tem_objetivo_ = false;
    double objetivo_x_ = 0.0;
    double objetivo_y_ = 0.0;
    int ciclos_no_mesmo_objetivo_ = 0;
    std::mt19937 gerador_aleatorio_;

    // --- ARQUIVOS E ROS 2 ---
    std::string caminho_mapa_;
    std::string caminho_log_;
    std::ofstream arquivo_log_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_vel_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
    rclcpp::TimerBase::SharedPtr timer_controle_;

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
        robo_x_ = msg->pose.pose.position.x;
        robo_y_ = msg->pose.pose.position.y;

        // Converte Quaternion para ângulo de guinada (Yaw) em radianos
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
        if (!odom_recebida_) return;

        // Reinicia distâncias mínimas de segurança para o ciclo atual
        dist_frente_ = 10.0;
        dist_esquerda_ = 10.0;
        dist_direita_ = 10.0;

        int num_raios = msg->ranges.size();
        for (int i = 0; i < num_raios; ++i) {
            float distancia = msg->ranges[i];
            double angulo_relativo = msg->angle_min + i * msg->angle_increment;

            // Normaliza ângulo relativo entre -PI e +PI
            while (angulo_relativo > M_PI) angulo_relativo -= 2.0 * M_PI;
            while (angulo_relativo < -M_PI) angulo_relativo += 2.0 * M_PI;

            // Ignora leituras inválidas (infinito ou NaN)
            bool atingiu_obstaculo = std::isfinite(distancia) &&
                                     distancia >= msg->range_min &&
                                     distancia <= msg->range_max;

            double alcance_efetivo = atingiu_obstaculo ? distancia : msg->range_max;

            // Monitora setores frontais e laterais para desvio imediato (Requisito 5b e 6)
            if (atingiu_obstaculo) {
                if (std::abs(angulo_relativo) < 0.45) { // Cone frontal (~25 graus cada lado)
                    dist_frente_ = std::min(dist_frente_, static_cast<double>(distancia));
                } else if (angulo_relativo >= 0.45 && angulo_relativo < 1.3) {
                    dist_esquerda_ = std::min(dist_esquerda_, static_cast<double>(distancia));
                } else if (angulo_relativo <= -0.45 && angulo_relativo > -1.3) {
                    dist_direita_ = std::min(dist_direita_, static_cast<double>(distancia));
                }
            }

            // Traçado de raio (Raycasting) na grade para marcar espaço livre (0) e obstáculo (1)
            double angulo_global = robo_yaw_ + angulo_relativo;
            double passo = resolucao_ * 0.5;

            for (double d = 0.0; d < alcance_efetivo; d += passo) {
                double px = robo_x_ + d * std::cos(angulo_global);
                double py = robo_y_ + d * std::sin(angulo_global);
                int gx, gy;
                if (mundoParaGrade(px, py, gx, gy)) {
                    int idx = indiceGrade(gx, gy);
                    // Só marca como livre (0) se ainda não foi confirmado como obstáculo (1)
                    if (grade_interna_[idx] != 1) {
                        grade_interna_[idx] = 0;
                    }
                }
            }

            // Se o raio bateu em algo dentro do alcance, marca a célula final como obstáculo (1)
            if (atingiu_obstaculo) {
                double ox = robo_x_ + distancia * std::cos(angulo_global);
                double oy = robo_y_ + distancia * std::sin(angulo_global);
                int gx, gy;
                if (mundoParaGrade(ox, oy, gx, gy)) {
                    grade_interna_[indiceGrade(gx, gy)] = 1;
                }
            }
        }

        // Atualiza a grade inflada para bloquear passagens estreitas (ex: entre 4 pernas de cadeira)
        atualizarGradeInflada();
        scan_recebido_ = true;
    }

    // =========================================================================
    // INFLAÇÃO DE OBSTÁCULOS (Requisito 6 e 7: Pernas de Cadeiras e Largura do Robô)
    // =========================================================================
    void atualizarGradeInflada() {
        std::fill(grade_inflada_.begin(), grade_inflada_.end(), 0);
        int raio_celulas = static_cast<int>(std::ceil(raio_seguranca_robo_ / resolucao_));

        for (int y = 0; y < altura_grade_; ++y) {
            for (int x = 0; x < largura_grade_; ++x) {
                if (grade_interna_[indiceGrade(x, y)] == 1) {
                    // Expande o obstáculo pelo raio do robô.
                    // Se houver 4 pernas de cadeira, suas áreas expandidas se fundem,
                    // marcando o interior da cadeira como intransponível (1).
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
    // VERIFICAÇÃO DE PASSAGEM LIVRE ENTRE DOIS OBSTÁCULOS (Requisito 7)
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
                // Se qualquer ponto no trajeto cair na grade inflada (ex: vão estreito de cadeira),
                // o robô conclui que não cabe entre os obstáculos.
                if (grade_inflada_[indiceGrade(gx, gy)] == 1) {
                    return false;
                }
            }
        }
        return true;
    }

    // =========================================================================
    // DETECÇÃO DE FRONTEIRAS E AVALIAÇÃO POR MDP (Coverage-Based Frontier)
    // =========================================================================
    std::vector<Fronteira> detectarFronteirasMDP() {
        std::vector<Fronteira> fronteiras;

        for (int y = 2; y < altura_grade_ - 2; ++y) {
            for (int x = 2; x < largura_grade_ - 2; ++x) {
                int idx = indiceGrade(x, y);

                // Uma fronteira é uma célula LIVRE (0) e SEGURA (grade_inflada == 0)
                if (grade_interna_[idx] == 0 && grade_inflada_[idx] == 0) {
                    int desconhecidos_vizinhos = 0;

                    // Conta quantas células desconhecidas (-1) existem numa janela 5x5 ao redor
                    // Isso mede o ganho de cobertura (Coverage-Based Frontier Exploration)
                    for (int dy = -2; dy <= 2; ++dy) {
                        for (int dx = -2; dx <= 2; ++dx) {
                            if (grade_interna_[indiceGrade(x + dx, y + dy)] == -1) {
                                desconhecidos_vizinhos++;
                            }
                        }
                    }

                    // Se há pelo menos 3 células desconhecidas próximas, é uma fronteira válida
                    if (desconhecidos_vizinhos >= 3) {
                        Fronteira f;
                        f.gx = x;
                        f.gy = y;
                        gradeParaMundo(x, y, f.wx, f.wy);
                        f.ganho_cobertura = desconhecidos_vizinhos;

                        double dist = std::hypot(f.wx - robo_x_, f.wy - robo_y_);
                        // Ignora fronteiras muito em cima do próprio robô
                        if (dist > 0.40) {
                            // Equação de Valor do MDP:
                            // Recompensa = ganho_cobertura descontado pela distância (gamma^passos)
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
            return false; // Exploração concluída!
        }

        // Ordena fronteiras da maior utilidade MDP para a menor
        std::sort(fronteiras.begin(), fronteiras.end(), [](const Fronteira& a, const Fronteira& b) {
            return a.utilidade_mdp > b.utilidade_mdp;
        });

        // Filtra fronteiras cuja linha de visão direta é navegável (cabe o robô)
        std::vector<Fronteira> navegaveis;
        for (const auto& f : fronteiras) {
            if (caminhoEhNavegavel(f.wx, f.wy)) {
                navegaveis.push_back(f);
            }
        }

        // Se nenhuma tem linha reta livre, usa a lista geral para contornar estantes
        const auto& candidatas = navegaveis.empty() ? fronteiras : navegaveis;

        std::uniform_real_distribution<double> dist_prob(0.0, 1.0);
        double sorteio = dist_prob(gerador_aleatorio_);

        Fronteira escolhida;
        if (sorteio < epsilon_exploracao_ && candidatas.size() > 1) {
            // EXPLORATION (Exploração): Escolhe aleatoriamente entre as fronteiras disponíveis
            // para descobrir novas regiões da livraria e evitar ficar preso em um corredor.
            std::uniform_int_distribution<size_t> dist_idx(0, candidatas.size() - 1);
            escolhida = candidatas[dist_idx(gerador_aleatorio_)];
            RCLCPP_INFO(this->get_logger(), "[MDP - EXPLORATION] Novo alvo distante: (%.2f, %.2f)", escolhida.wx, escolhida.wy);
        } else {
            // EXPLOITATION (Explotação): Escolhe a fronteira com maior utilidade esperada no MDP
            // maximizando a cobertura imediata com o menor custo.
            escolhida = candidatas.front();
            RCLCPP_INFO(this->get_logger(), "[MDP - EXPLOITATION] Melhor alvo de cobertura: (%.2f, %.2f) | Utilidade: %.2f",
                        escolhida.wx, escolhida.wy, escolhida.utilidade_mdp);
        }

        objetivo_x_ = escolhida.wx;
        objetivo_y_ = escolhida.wy;
        tem_objetivo_ = true;
        ciclos_no_mesmo_objetivo_ = 0;
        return true;
    }

    // =========================================================================
    // CICLO PRINCIPAL DE NAVEGAÇÃO, DESVIO DE OBSTÁCULOS E CONTROLE
    // =========================================================================
    void cicloDecisaoMDP() {
        if (!odom_recebida_ || !scan_recebido_) return;

        geometry_msgs::msg::Twist cmd;

        // 1. VERIFICAÇÃO DE SEGURANÇA E DESVIO DE OBSTÁCULOS (Requisito 5b, 6 e 7)
        // Se há obstáculo a menos de 0.45m à frente (incluindo pernas de cadeiras ou quinas de estantes)
        if (dist_frente_ < 0.45) {
            cmd.linear.x = 0.0;

            // Decide girar para o lado com maior espaço livre
            if (dist_esquerda_ >= dist_direita_) {
                cmd.angular.z = 0.6; // Gira para a esquerda
                if (!em_desvio_) {
                    registrarLog("DESVIO DE OBSTACULO: Obstaculo detectado a " + std::to_string(dist_frente_) +
                                 "m. Decisao: Girar para ESQUERDA na posicao (" +
                                 std::to_string(robo_x_) + ", " + std::to_string(robo_y_) + ").");
                    em_desvio_ = true;
                }
            } else {
                cmd.angular.z = -0.6; // Gira para a direita
                if (!em_desvio_) {
                    registrarLog("DESVIO DE OBSTACULO: Obstaculo detectado a " + std::to_string(dist_frente_) +
                                 "m. Decisao: Girar para DIREITA na posicao (" +
                                 std::to_string(robo_x_) + ", " + std::to_string(robo_y_) + ").");
                    em_desvio_ = true;
                }
            }

            // Cancela o objetivo atual se o caminho estava bloqueado por um obstáculo baixo/cadeira
            tem_objetivo_ = false;
            pub_vel_->publish(cmd);
            return;
        } else {
            em_desvio_ = false;
        }

        // 2. SELEÇÃO DE FRONTEIRA VIA MDP
        ciclos_no_mesmo_objetivo_++;
        double dist_objetivo = std::hypot(objetivo_x_ - robo_x_, objetivo_y_ - robo_y_);

        // Reavalia o MDP se não tem objetivo, se já chegou perto (< 0.30m) ou se demorou demais (timeout de 15s)
        if (!tem_objetivo_ || dist_objetivo < 0.30 || ciclos_no_mesmo_objetivo_ > 75) {
            // Salva o mapa periodicamente a cada nova meta atingida
            salvarMapaTexto();

            if (!selecionarProximaFronteira()) {
                // Não há mais fronteiras alcançáveis: exploração concluída!
                pararRobo();
                salvarMapaTexto();
                registrarLog("FIM DA EXPLORACAO - Todas as fronteiras acessiveis foram cobertas.");
                RCLCPP_INFO(this->get_logger(), "Exploracao concluida! Mapa salvo em: %s", caminho_mapa_.c_str());
                rclcpp::shutdown();
                return;
            }
        }

        // 3. CONTROLE PROPORCIONAL PARA IR ATÉ A FRONTEIRA ESCOLHIDA
        double angulo_desejado = std::atan2(objetivo_y_ - robo_y_, objetivo_x_ - robo_x_);
        double erro_angular = angulo_desejado - robo_yaw_;

        // Normaliza erro angular entre -PI e +PI
        while (erro_angular > M_PI) erro_angular -= 2.0 * M_PI;
        while (erro_angular < -M_PI) erro_angular += 2.0 * M_PI;

        // Se o erro de orientação for grande (> ~25 graus), gira no próprio eixo antes de acelerar
        if (std::abs(erro_angular) > 0.45) {
            cmd.linear.x = 0.05;
            cmd.angular.z = (erro_angular > 0) ? 0.5 : -0.5;
        } else {
            // Avança suavemente ajustando a direção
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
    // GRAVAÇÃO DO MAPA BINÁRIO EM TEXTO PLANO (Requisito 2: 0 = Livre, 1 = Obstáculo)
    // =========================================================================
    void salvarMapaTexto() {
        std::ofstream arquivo_mapa(caminho_mapa_, std::ios::out | std::ios::trunc);
        if (!arquivo_mapa.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Erro ao abrir arquivo de mapa: %s", caminho_mapa_.c_str());
            return;
        }

        // Percorre a grade de cima para baixo (eixo Y invertido na escrita para visualização natural)
        for (int y = altura_grade_ - 1; y >= 0; --y) {
            for (int x = 0; x < largura_grade_; ++x) {
                int valor = grade_interna_[indiceGrade(x, y)];
                // Requisito 2: 0 para locais onde não há obstáculos, 1 onde há obstáculos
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
    rclcpp::shutdown();
    return 0;
}


git config --global user.name "Antonio Carlos Peron Junior"
git config --global user.email "acperonjr@gmail.com"
git config --global init.defaultBranch main