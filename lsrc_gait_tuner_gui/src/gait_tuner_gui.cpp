// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).
//
// gait_tuner_gui: desktop GUI of lsrc_mov_control/gait_tuner (runs on your computer, the tuner on the robot).
//   - Starts and stops the movement being tuned: it publishes the command a few times per second, so if the GUI
//     closes or the network drops, the robot stops (gait_tuner goes to standby after tuner.command_timeout_s).
//   - Changes the gait parameters of that movement with buttons or keys; gait_tuner applies them at the next step.
//   - Shows the warnings of gait_tuner and of the kinematic translator (unreachable feet, joints slowed down...).
//   - Saves: gait_tuner writes the gait on the robot and the GUI writes the same YAML on this computer.

#include <QApplication>
#include <QCloseEvent>
#include <QDateTime>
#include <QFont>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QKeySequence>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/log.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace
{

// Gait of one movement, as the GUI edits it (standby and trims always filled in).
struct Gait
{
  double duty{0.5}, freq{1.0}, length{0.0}, height{0.0}, out{0.0};
  std::vector<double> standby;   // n_legs * 3
  std::vector<double> scale;     // n_legs
};

// One editable value: label, key pair (+/-), step and how to read and change it in a Gait.
struct Row
{
  QString label, unit, help;
  int key_up{0}, key_down{0};
  double step{1.0};
  int decimals{1};
  std::function<double(const Gait &)> get;
  std::function<void(Gait &, double)> add;
  std::vector<std::string> params;   // parameters (without movement.<name>.) that change
  QLabel * value{nullptr};
  QLabel * initial{nullptr};
};

const std::map<std::string, QString> kMovementLabels = {
  {"forward", "Avanzar"}, {"backward", "Retroceder"}, {"side_left", "Lateral izq."},
  {"side_right", "Lateral der."}, {"spin_left", "Girar izq."}, {"spin_right", "Girar der."}};

}  // namespace

class TunerWindow : public QWidget
{
public:
  explicit TunerWindow(rclcpp::Node::SharedPtr node)
  : node_(node)
  {
    const auto robot = node_->declare_parameter<std::string>("robot_name", "robot");
    tuner_ = node_->declare_parameter<std::string>("tuner_node", "/" + robot + "/gait_tuner");
    local_output_ = node_->declare_parameter<std::string>("local_output_file", "");
    const double rate = node_->declare_parameter("command_rate_hz", 5.0);

    params_client_ = std::make_shared<rclcpp::AsyncParametersClient>(node_, tuner_);
    save_client_ = node_->create_client<std_srvs::srv::Trigger>(tuner_ + "/save");
    command_pub_ = node_->create_publisher<std_msgs::msg::String>(tuner_ + "/command", 10);
    state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      tuner_ + "/state", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
        state_ = QString::fromStdString(m->data);
        last_state_ = node_->now();
      });
    rosout_sub_ = node_->create_subscription<rcl_interfaces::msg::Log>(
      "/rosout", rclcpp::QoS(100), [this](rcl_interfaces::msg::Log::ConstSharedPtr m) {on_log(*m);});

    build_ui();
    setWindowTitle(QString("Gait tuner - %1").arg(QString::fromStdString(tuner_)));

    auto * ros_timer = new QTimer(this);
    connect(ros_timer, &QTimer::timeout, this, [this]() {tick();});
    ros_timer->start(20);
    auto * cmd_timer = new QTimer(this);
    connect(cmd_timer, &QTimer::timeout, this, [this]() {publish_command();});
    cmd_timer->start(static_cast<int>(1000.0 / std::max(1.0, rate)));
  }

protected:
  void keyPressEvent(QKeyEvent * e) override
  {
    if (e->key() == Qt::Key_Space || e->key() == Qt::Key_Escape) {stop(); return;}
    if (e->key() == Qt::Key_S && (e->modifiers() & Qt::ControlModifier)) {save(); return;}
    if (e->key() >= Qt::Key_1 && e->key() <= Qt::Key_9) {
      const size_t i = static_cast<size_t>(e->key() - Qt::Key_1);
      if (i < movements_.size()) {start(movements_[i]);}
      return;
    }
    const double mult = (e->modifiers() & Qt::ShiftModifier) ? 5.0 : 1.0;
    for (auto & row : rows_) {
      if (e->key() == row.key_up) {change(row, row.step * mult); return;}
      if (e->key() == row.key_down) {change(row, -row.step * mult); return;}
    }
    QWidget::keyPressEvent(e);
  }

  void closeEvent(QCloseEvent * e) override
  {
    stop();
    if (unsaved_) {
      const auto answer = QMessageBox::question(this, "Cambios sin guardar",
          "Hay cambios sin guardar. ¿Guardarlos antes de salir?",
          QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel);
      if (answer == QMessageBox::Cancel) {e->ignore(); return;}
      if (answer == QMessageBox::Save) {
        save();
        // Wait for the answer of the robot (at most 3 s).
        for (int i = 0; i < 150 && saving_; ++i) {rclcpp::spin_some(node_); QThread_msleep(20);}
      }
    }
    for (int i = 0; i < 3; ++i) {publish_command(); rclcpp::spin_some(node_);}
    e->accept();
  }

private:
  static void QThread_msleep(int ms) {rclcpp::sleep_for(std::chrono::milliseconds(ms));}

  // ---------------- UI ----------------

  QPushButton * button(const QString & text, const char * color = nullptr)
  {
    auto * b = new QPushButton(text);
    b->setFocusPolicy(Qt::NoFocus);   // keys always go to the window
    if (color) {b->setStyleSheet(QString("background-color: %1; color: white; font-weight: bold;").arg(color));}
    return b;
  }

  void build_ui()
  {
    auto * root = new QVBoxLayout(this);
    link_ = new QLabel("Buscando gait_tuner en el robot...");
    link_->setStyleSheet("color: #b00020; font-weight: bold;");
    root->addWidget(link_);

    auto * mov_box = new QGroupBox("Movimiento (teclas 1-9; espacio o Esc = PARAR)");
    movement_layout_ = new QHBoxLayout(mov_box);
    auto * stop_button = button("PARAR (espacio)", "#b00020");
    stop_button->setMinimumHeight(44);
    connect(stop_button, &QPushButton::clicked, this, [this]() {stop();});
    movement_layout_->addWidget(stop_button);
    root->addWidget(mov_box);

    editing_ = new QLabel("Editando: -");
    QFont f = editing_->font();
    f.setPointSize(f.pointSize() + 3);
    f.setBold(true);
    editing_->setFont(f);
    root->addWidget(editing_);

    auto * grid_box = new QGroupBox(
      "Parámetros del gait (se aplican en el siguiente paso; Mayúsculas = paso x5)");
    grid_ = new QGridLayout(grid_box);
    int c = 0;
    for (const char * h : {"Parámetro", "Teclas", "", "Valor", "", "Guardado", "Qué hace"}) {
      auto * l = new QLabel(QString("<b>%1</b>").arg(h));
      grid_->addWidget(l, 0, c++);
    }
    root->addWidget(grid_box);

    speed_ = new QLabel;
    speed_->setStyleSheet("color: #1e5a8a; font-weight: bold;");
    root->addWidget(speed_);

    auto * actions = new QHBoxLayout;
    auto * save_button = button("Guardar (Ctrl+S)", "#1e8a5a");
    connect(save_button, &QPushButton::clicked, this, [this]() {save();});
    auto * revert = button("Volver a los valores del inicio (este movimiento)");
    connect(revert, &QPushButton::clicked, this, [this]() {revert_movement();});
    actions->addWidget(save_button);
    actions->addWidget(revert);
    root->addLayout(actions);

    status_ = new QLabel;
    status_->setWordWrap(true);
    root->addWidget(status_);

    auto * log_box = new QGroupBox("Avisos del robot (gait_tuner y kinematic_translator)");
    auto * log_layout = new QVBoxLayout(log_box);
    log_ = new QPlainTextEdit;
    log_->setReadOnly(true);
    log_->setFocusPolicy(Qt::NoFocus);
    log_->setMaximumBlockCount(300);
    log_->setMinimumHeight(110);
    log_layout->addWidget(log_);
    root->addWidget(log_box);
    resize(900, 780);
  }

  void add_rows()
  {
    const size_t n = legs_.size();
    auto field = [](double Gait::* m) {
        return std::function<double(const Gait &)>([m](const Gait & g) {return g.*m;});
      };
    auto add_field = [](double Gait::* m) {
        return std::function<void(Gait &, double)>([m](Gait & g, double d) {g.*m += d;});
      };
    rows_ = {
      {"Duty factor", "", "Fracción del ciclo con el pie en el suelo (empujando)", Qt::Key_Q, Qt::Key_A, 0.01, 2,
        field(&Gait::duty), add_field(&Gait::duty), {"duty_factor"}},
      {"Frecuencia", "Hz", "Ciclos por segundo (más = más rápido)", Qt::Key_W, Qt::Key_S, 0.05, 2,
        field(&Gait::freq), add_field(&Gait::freq), {"frequency_hz"}},
      {"Longitud de paso", "mm", "Recorrido del pie en cada ciclo", Qt::Key_E, Qt::Key_D, 1.0, 1,
        field(&Gait::length), add_field(&Gait::length), {"step_length_mm"}},
      {"Altura de paso", "mm", "Cuánto sube el pie en el swing", Qt::Key_R, Qt::Key_F, 1.0, 1,
        field(&Gait::height), add_field(&Gait::height), {"step_height_mm"}},
      {"Apertura en el swing", "mm", "El pie se abre hacia fuera al levantarse (step_out)", Qt::Key_T, Qt::Key_G,
        1.0, 1, field(&Gait::out), add_field(&Gait::out), {"step_out_mm"}},
      {"Pies: delante/detrás (x)", "mm", "Postura base: + = pies más adelantados", Qt::Key_Y, Qt::Key_H, 1.0, 1,
        [](const Gait & g) {return g.standby[0];},
        [n](Gait & g, double d) {for (size_t i = 0; i < n; ++i) {g.standby[i * 3] += d;}}, {"standby_mm"}},
      {"Pies: abiertos (|y|)", "mm", "Postura base: + = pies más separados del cuerpo", Qt::Key_U, Qt::Key_J, 1.0, 1,
        [](const Gait & g) {return std::abs(g.standby[1]);},
        [this, n](Gait & g, double d) {
          for (size_t i = 0; i < n; ++i) {g.standby[i * 3 + 1] += (legs_origin_y_[i] >= 0.0 ? d : -d);}
        }, {"standby_mm"}},
      {"Pies: altura (z)", "mm", "Postura base: − = el pie baja y apoya más fuerte (más carga y empuje)",
        Qt::Key_I, Qt::Key_K, 1.0, 1,
        [](const Gait & g) {return g.standby[2];},
        [n](Gait & g, double d) {for (size_t i = 0; i < n; ++i) {g.standby[i * 3 + 2] += d;}}, {"standby_mm"}},
    };
    const std::vector<std::pair<int, int>> trim_keys = {{Qt::Key_O, Qt::Key_L}, {Qt::Key_P, Qt::Key_Ntilde}};
    for (size_t i = 0; i < n; ++i) {
      Row r{QString("Escala de paso: %1").arg(QString::fromStdString(legs_[i])), "x",
        "Corrige el rumbo: + = esa pierna da pasos más largos",
        i < trim_keys.size() ? trim_keys[i].first : 0, i < trim_keys.size() ? trim_keys[i].second : 0, 0.02, 2,
        [i](const Gait & g) {return g.scale[i];},
        [i](Gait & g, double d) {g.scale[i] += d;}, {"leg_step_scale"}};
      rows_.push_back(r);
    }

    int r = 1;
    for (auto & row : rows_) {
      grid_->addWidget(new QLabel(row.label + (row.unit.isEmpty() ? "" : " [" + row.unit + "]")), r, 0);
      QString keys = row.key_up ?
        QString("%1 / %2").arg(QKeySequence(row.key_up).toString(), QKeySequence(row.key_down).toString()) : "";
      grid_->addWidget(new QLabel(keys), r, 1);
      auto * minus = button("−");
      auto * plus = button("+");
      minus->setMaximumWidth(40);
      plus->setMaximumWidth(40);
      Row * p = &row;
      connect(minus, &QPushButton::clicked, this, [this, p]() {change(*p, -p->step);});
      connect(plus, &QPushButton::clicked, this, [this, p]() {change(*p, p->step);});
      row.value = new QLabel("-");
      row.value->setMinimumWidth(80);
      row.value->setAlignment(Qt::AlignCenter);
      QFont f = row.value->font();
      f.setBold(true);
      row.value->setFont(f);
      row.initial = new QLabel("-");
      row.initial->setStyleSheet("color: #777;");
      auto * help = new QLabel(row.help);
      help->setStyleSheet("color: #555;");
      grid_->addWidget(minus, r, 2);
      grid_->addWidget(row.value, r, 3);
      grid_->addWidget(plus, r, 4);
      grid_->addWidget(row.initial, r, 5);
      grid_->addWidget(help, r, 6);
      ++r;
    }
  }

  // ---------------- Loading ----------------

  void tick()
  {
    rclcpp::spin_some(node_);
    const bool alive = last_state_.nanoseconds() > 0 && (node_->now() - last_state_).seconds() < 1.5;
    if (!loaded_) {
      if (!loading_ && params_client_->service_is_ready()) {load_robot();}
    }
    if (alive && loaded_) {
      link_->setText("Conectado a " + QString::fromStdString(tuner_) + "   [" + state_ + "]");
      link_->setStyleSheet("color: #1e8a5a; font-weight: bold;");
    } else if (loaded_) {
      link_->setText("Sin respuesta de gait_tuner (¿red? ¿nodo caído?). El robot para solo si deja de oír a la GUI.");
      link_->setStyleSheet("color: #b00020; font-weight: bold;");
    }
  }

  void load_robot()
  {
    loading_ = true;
    params_client_->get_parameters(
      {"legs", "movements_enabled", "speed.max_frequency_hz"},
      [this](std::shared_future<std::vector<rclcpp::Parameter>> fut) {
        const auto p = fut.get();
        legs_ = p[0].as_string_array();
        std::vector<std::string> names;
        for (const auto & n : legs_) {
          names.push_back("leg." + n + ".standby_mm");
          names.push_back("leg." + n + ".origin_mm");
        }
        for (const auto & m : p[1].as_string_array()) {
          if (kMovementLabels.count(m)) {movements_.push_back(m);}
        }
        max_freq_ = p[2].as_double();
        for (const auto & m : movements_) {
          for (const auto & f : fields()) {names.push_back("movement." + m + "." + f);}
        }
        params_client_->get_parameters(names,
          [this](std::shared_future<std::vector<rclcpp::Parameter>> f2) {on_loaded(f2.get());});
      });
  }

  void on_loaded(const std::vector<rclcpp::Parameter> & p)
  {
    const size_t n = legs_.size();
    size_t k = 0;
    leg_standby_.clear();
    for (size_t i = 0; i < n; ++i) {
      const auto s = p[k++].as_double_array();
      const auto o = p[k++].as_double_array();
      leg_standby_.insert(leg_standby_.end(), s.begin(), s.end());
      legs_origin_y_.push_back(o.size() == 3 ? o[1] : 0.0);
      legs_radius_.push_back(o.size() == 3 ? std::hypot(o[0], o[1]) : 0.0);
    }
    for (const auto & m : movements_) {
      const Gait g = gait_from(p, k);
      k += fields().size();
      gaits_[m] = g;
      initial_[m] = g;
    }
    add_rows();
    for (size_t i = 0; i < movements_.size(); ++i) {
      const auto m = movements_[i];
      auto * b = button(QString("%1  %2").arg(i + 1).arg(kMovementLabels.at(m)));
      b->setMinimumHeight(44);
      b->setCheckable(true);
      connect(b, &QPushButton::clicked, this, [this, m]() {start(m);});
      movement_layout_->insertWidget(static_cast<int>(i), b);
      movement_buttons_[m] = b;
    }
    if (!movements_.empty()) {select(movements_.front());}
    loaded_ = true;
    status("Gait cargado del robot. Pulsa un movimiento (o 1-9) para empezar y espacio para parar.");
  }

  // ---------------- Actions ----------------

  void select(const std::string & m)
  {
    editing_mov_ = m;
    editing_->setText("Editando: " + kMovementLabels.at(m));
    refresh();
  }

  void start(const std::string & m)
  {
    select(m);
    command_ = m;
    for (auto & [name, b] : movement_buttons_) {b->setChecked(name == m);}
    publish_command();
  }

  void stop()
  {
    command_ = "standby";
    for (auto & [name, b] : movement_buttons_) {b->setChecked(false);}
    publish_command();
  }

  void publish_command()
  {
    std_msgs::msg::String msg;
    msg.data = command_;
    command_pub_->publish(msg);
  }

  void change(Row & row, double delta)
  {
    if (!loaded_ || editing_mov_.empty()) {return;}
    // The GUI keeps what it asked for, so quick repeated presses add up; if the robot rejects a value, the GUI
    // reads the real values back (resync).
    Gait g = gaits_.at(editing_mov_);
    row.add(g, delta);
    g = rounded(g);
    gaits_[editing_mov_] = g;
    refresh();
    send(editing_mov_, g, row.params);
  }

  static Gait rounded(Gait g)
  {
    g.duty = round(g.duty, 3);
    g.freq = round(g.freq, 3);
    g.length = round(g.length, 1);
    g.height = round(g.height, 1);
    g.out = round(g.out, 1);
    g.standby = round(g.standby, 1);
    g.scale = round(g.scale, 3);
    return g;
  }

  static std::vector<std::string> fields()
  {
    return {"duty_factor", "frequency_hz", "step_length_mm", "step_height_mm", "step_out_mm", "standby_mm",
      "leg_step_scale"};
  }

  // Gait of movement m from its parameters (in the order of fields()).
  Gait gait_from(const std::vector<rclcpp::Parameter> & p, size_t k) const
  {
    Gait g;
    g.duty = p[k].as_double();
    g.freq = p[k + 1].as_double();
    g.length = p[k + 2].as_double();
    g.height = p[k + 3].as_double();
    g.out = p[k + 4].as_double();
    g.standby = p[k + 5].as_double_array();
    g.scale = p[k + 6].as_double_array();
    if (g.standby.size() != legs_.size() * 3) {g.standby = leg_standby_;}
    if (g.scale.size() != legs_.size()) {g.scale.assign(legs_.size(), 1.0);}
    return g;
  }

  void resync(const std::string & m)
  {
    std::vector<std::string> names;
    for (const auto & f : fields()) {names.push_back("movement." + m + "." + f);}
    params_client_->get_parameters(names, [this, m](std::shared_future<std::vector<rclcpp::Parameter>> fut) {
        gaits_[m] = gait_from(fut.get(), 0);
        refresh();
      });
  }

  void revert_movement()
  {
    if (!loaded_ || editing_mov_.empty()) {return;}
    gaits_[editing_mov_] = initial_.at(editing_mov_);
    refresh();
    send(editing_mov_, initial_.at(editing_mov_), fields());
  }

  // Sends the changed parameters to gait_tuner (it checks them against its safe ranges).
  void send(const std::string & m, const Gait & g, const std::vector<std::string> & fields)
  {
    std::vector<rclcpp::Parameter> params;
    for (const auto & f : fields) {
      const std::string name = "movement." + m + "." + f;
      if (f == "duty_factor") {params.emplace_back(name, round(g.duty, 3));}
      if (f == "frequency_hz") {params.emplace_back(name, round(g.freq, 3));}
      if (f == "step_length_mm") {params.emplace_back(name, round(g.length, 1));}
      if (f == "step_height_mm") {params.emplace_back(name, round(g.height, 1));}
      if (f == "step_out_mm") {params.emplace_back(name, round(g.out, 1));}
      if (f == "standby_mm") {params.emplace_back(name, round(g.standby, 1));}
      if (f == "leg_step_scale") {params.emplace_back(name, round(g.scale, 3));}
    }
    params_client_->set_parameters(params,
      [this, m](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> fut) {
        for (const auto & r : fut.get()) {
          if (!r.successful) {
            status("Rechazado por el robot: " + QString::fromStdString(r.reason), true);
            resync(m);
            return;
          }
        }
        unsaved_ = true;
        status("Aplicado (se nota en el siguiente paso). Sin guardar.");
        refresh();
      });
  }

  void save()
  {
    if (!loaded_ || saving_) {return;}
    if (!save_client_->service_is_ready()) {status("El servicio save de gait_tuner no responde.", true); return;}
    saving_ = true;
    save_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>(),
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
        saving_ = false;
        const auto res = fut.get();
        if (!res->success) {status("No se pudo guardar en el robot: " + QString::fromStdString(res->message), true); return;}
        QString where = "en el robot";
        if (!local_output_.empty()) {
          std::ofstream f(local_output_);
          f << res->message;
          f.close();
          where += f ? QString(" y en este ordenador (%1)").arg(QString::fromStdString(local_output_)) :
            QString(" (en este ordenador NO: no se pudo escribir %1)").arg(QString::fromStdString(local_output_));
        }
        unsaved_ = false;
        initial_ = gaits_;
        refresh();
        status("Guardado " + where + ". " + QDateTime::currentDateTime().toString("HH:mm:ss"));
      });
  }

  // ---------------- Display ----------------

  void refresh()
  {
    if (editing_mov_.empty() || !gaits_.count(editing_mov_)) {return;}
    const Gait & g = gaits_.at(editing_mov_);
    const Gait & g0 = initial_.at(editing_mov_);
    for (auto & row : rows_) {
      const double v = row.get(g), v0 = row.get(g0);
      row.value->setText(QString::number(v, 'f', row.decimals));
      row.value->setStyleSheet(std::abs(v - v0) > 1e-6 ? "color: #c05000;" : "");
      row.initial->setText(QString::number(v0, 'f', row.decimals));
    }
    // Theoretical speed if the feet do not slip: the body moves one step length per cycle.
    const double v = g.length * g.freq;
    QString text;
    if (editing_mov_ == "spin_left" || editing_mov_ == "spin_right") {
      double r = 0.0;
      for (double x : legs_radius_) {r += x / static_cast<double>(legs_radius_.size());}
      text = QString("Giro teórico sin resbalar: %1 °/s").arg(r > 0 ? v / r * 180.0 / M_PI : 0.0, 0, 'f', 1);
    } else {
      text = QString("Velocidad teórica sin resbalar: %1 mm/s").arg(v, 0, 'f', 1);
    }
    speed_->setText(text + QString("   ·   frecuencia máxima permitida: %1 Hz").arg(max_freq_, 0, 'f', 2));
  }

  void status(const QString & text, bool error = false)
  {
    status_->setText(text);
    status_->setStyleSheet(error ? "color: #b00020; font-weight: bold;" : "color: #333;");
  }

  void on_log(const rcl_interfaces::msg::Log & m)
  {
    if (m.level < rcl_interfaces::msg::Log::WARN) {return;}
    if (m.name.find("kinematic_translator") == std::string::npos && m.name.find("gait_tuner") == std::string::npos) {
      return;
    }
    log_->appendPlainText(QString("%1  %2: %3").arg(QDateTime::currentDateTime().toString("HH:mm:ss"),
      QString::fromStdString(m.name.substr(m.name.rfind('.') + 1)), QString::fromStdString(m.msg)));
  }

  static double round(double v, int d) {const double s = std::pow(10.0, d); return std::round(v * s) / s;}
  static std::vector<double> round(std::vector<double> v, int d) {for (auto & x : v) {x = round(x, d);} return v;}

  rclcpp::Node::SharedPtr node_;
  std::string tuner_, local_output_;
  std::shared_ptr<rclcpp::AsyncParametersClient> params_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr rosout_sub_;

  bool loading_{false}, loaded_{false}, unsaved_{false}, saving_{false};
  std::vector<std::string> legs_, movements_;
  std::vector<double> legs_origin_y_, legs_radius_, leg_standby_;
  double max_freq_{0.0};
  std::map<std::string, Gait> gaits_, initial_;
  std::string editing_mov_, command_{"standby"};
  QString state_;
  rclcpp::Time last_state_{0, 0, RCL_ROS_TIME};

  std::vector<Row> rows_;
  QLabel * link_{nullptr}, * editing_{nullptr}, * speed_{nullptr}, * status_{nullptr};
  QGridLayout * grid_{nullptr};
  QHBoxLayout * movement_layout_{nullptr};
  std::map<std::string, QPushButton *> movement_buttons_;
  QPlainTextEdit * log_{nullptr};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("gait_tuner_gui");
  TunerWindow window(node);
  window.show();
  const int code = app.exec();
  rclcpp::shutdown();
  return code;
}
