// Horloge simulée allégée pour le PR0.
//
// Gazebo publie son horloge à chaque pas de physique (2 ms, soit 500 Hz). Chaque nœud Python en temps simulé
// la recevait et la traitait : environ un demi-cœur de processeur par nœud, sans aucun bénéfice, puisque les
// boucles les plus rapides (pilote, outil) tournent à 50 Hz. Ce nœud C++ reçoit l'horloge brute du pont et
// republie /clock toutes les `periode` secondes de temps simulé (10 ms par défaut, 100 Hz). La physique
// reste au pas de 2 ms ; seule la diffusion de l'heure aux nœuds est espacée.
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

class Horloge : public rclcpp::Node
{
public:
  Horloge()
  : Node("horloge")
  {
    periode_ns_ = static_cast<int64_t>(declare_parameter("periode", 0.01) * 1e9);
    pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/pr0/horloge_gz", rclcpp::ClockQoS(),
      [this](rosgraph_msgs::msg::Clock::ConstSharedPtr m) {
        const int64_t t = static_cast<int64_t>(m->clock.sec) * 1000000000LL + m->clock.nanosec;
        // retour en arrière = simulation réinitialisée : on suit immédiatement
        if (dernier_ < 0 || t < dernier_ || t - dernier_ >= periode_ns_) {
          dernier_ = t;
          pub_->publish(*m);
        }
      });
  }

private:
  int64_t periode_ns_{10000000};
  int64_t dernier_{-1};
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Horloge>());
  rclcpp::shutdown();
  return 0;
}
