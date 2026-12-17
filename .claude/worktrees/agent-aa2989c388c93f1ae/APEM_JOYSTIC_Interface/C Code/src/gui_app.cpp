#include "gui_app.h"

#include <cstdio>
#ifdef HAVE_QT_GUI

#include <algorithm>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>

#include <QApplication>
#include <QCloseEvent>
#include <QColor>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QSizePolicy>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include "decoder.h"
#include "platform.h"

namespace {

static QString formatAxisValue(double value) {
    const double percentage = value * 100.0;
    return QString("%1%").arg(percentage, 0, 'f', 0);
}

class GuiRuntime {
public:
    explicit GuiRuntime(const app_config_t *config) {
        std::memset(&config_, 0, sizeof(config_));
        std::memcpy(&config_, config, sizeof(config_));
        joystick_state_init(&state_);
        joystick_state_init(&last_state_);

        if (platform_network_init() != 0) {
            throw std::runtime_error("Failed to initialize networking.");
        }
        network_ready_ = true;

        if (multicast_sender_init(&sender_, config_.multicast_addr, config_.port) != 0) {
            throw std::runtime_error("Failed to initialize multicast sender.");
        }
        sender_ready_ = true;

        if (can_backend_init(&backend_, config_.backend_name, config_.channel, config_.bitrate) != 0) {
            throw std::runtime_error("Failed to initialize CAN backend.");
        }
        backend_ready_ = true;

        if (can_backend_open(&backend_) != 0) {
            throw std::runtime_error("Failed to open the requested CAN interface. Check that it exists and is up.");
        }

        heartbeat_timer_ = platform_now_seconds();
    }

    ~GuiRuntime() {
        shutdown();
    }

    GuiRuntime(const GuiRuntime &) = delete;
    GuiRuntime &operator=(const GuiRuntime &) = delete;

    void poll() {
        can_frame_data_t frame;
        double now = platform_now_seconds();

        std::memset(&frame, 0, sizeof(frame));
        if (can_backend_recv_frame(&backend_, &frame, config_.poll_timeout_seconds) > 0 && frame.is_extended_id) {
            decode_can_frame(
                &state_,
                &config_.joystick,
                frame.arbitration_id,
                frame.data,
                frame.data_len,
                now
            );
        }

        now = platform_now_seconds();
        if (!can_backend_is_connected(&backend_) &&
            state_.connected &&
            (now - state_.last_update_time) >= config_.disconnect_timeout_seconds) {
            joystick_state_apply_disconnect(&state_);
        }

        if (!joystick_state_equals(&state_, &last_state_) ||
            (now - heartbeat_timer_) >= config_.heartbeat_interval_seconds) {
            if (multicast_sender_send_state(&sender_, &state_, now) == 0) {
                joystick_state_copy(&last_state_, &state_);
                heartbeat_timer_ = now;
            }
        }
    }

    const joystick_state_t &state() const {
        return state_;
    }

    void shutdown() {
        if (backend_ready_) {
            can_backend_shutdown(&backend_);
            backend_ready_ = false;
        }
        if (sender_ready_) {
            multicast_sender_close(&sender_);
            sender_ready_ = false;
        }
        if (network_ready_) {
            platform_network_cleanup();
            network_ready_ = false;
        }
    }

private:
    app_config_t config_;
    joystick_state_t state_;
    joystick_state_t last_state_;
    multicast_sender_t sender_;
    can_backend_t backend_;
    double heartbeat_timer_ = 0.0;
    bool network_ready_ = false;
    bool sender_ready_ = false;
    bool backend_ready_ = false;
};

class AxisBarWidget : public QWidget {
public:
    explicit AxisBarWidget(QWidget *parent = nullptr) : QWidget(parent) {
        setMinimumHeight(30);
    }

    void setValue(double value) {
        if (value < -1.0) {
            value = -1.0;
        } else if (value > 1.0) {
            value = 1.0;
        }
        value_ = value;
        update();
    }

protected:
    void paintEvent(QPaintEvent *) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing);

        const QRect rect = this->rect().adjusted(1, 4, -1, -4);
        const int midX = rect.center().x();
        const int halfWidth = rect.width() / 2;

        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor("#d8dde3"));
        painter.drawRoundedRect(rect, 6, 6);

        if (value_ < 0.0) {
            const int fillWidth = std::max(3, static_cast<int>(halfWidth * -value_));
            painter.setBrush(QColor("#2c8f4d"));
            painter.drawRoundedRect(midX - fillWidth, rect.top(), fillWidth, rect.height(), 6, 6);
        } else if (value_ > 0.0) {
            const int fillWidth = std::max(3, static_cast<int>(halfWidth * value_));
            painter.setBrush(QColor("#cf4a3c"));
            painter.drawRoundedRect(midX, rect.top(), fillWidth, rect.height(), 6, 6);
        }

        painter.setPen(QPen(QColor("#50606f"), 2));
        painter.drawLine(midX, rect.top() - 2, midX, rect.bottom() + 2);

        const int markerX = midX + static_cast<int>(halfWidth * value_);
        painter.setPen(QPen(QColor("#11202d"), 2));
        painter.setBrush(QColor("#fffaf0"));
        painter.drawEllipse(markerX - 7, rect.center().y() - 7, 14, 14);

        painter.setPen(QPen(QColor("#8a949e"), 1));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(rect, 6, 6);
    }

private:
    double value_ = 0.0;
};

class HatWidget : public QFrame {
public:
    explicit HatWidget(QWidget *parent = nullptr) : QFrame(parent) {
        setStyleSheet("QFrame { background-color: #ebe6da; border: 1px solid #a9a291; border-radius: 10px; }");
        setFixedSize(180, 140);

        auto *grid = new QGridLayout();
        grid->setContentsMargins(18, 14, 18, 12);
        grid->setSpacing(6);

        addCell(grid, "up", 0, 1, QString::fromUtf8("\u25b2"));
        addCell(grid, "left", 1, 0, QString::fromUtf8("\u25c0"));
        addCell(grid, "center", 1, 1, QString::fromUtf8("\u2022"));
        addCell(grid, "right", 1, 2, QString::fromUtf8("\u25b6"));
        addCell(grid, "down", 2, 1, QString::fromUtf8("\u25bc"));

        coordLabel_ = new QLabel("(0, 0)");
        coordLabel_->setAlignment(Qt::AlignCenter);
        coordLabel_->setStyleSheet("border: none; font-weight: bold; color: #36424f;");
        grid->addWidget(coordLabel_, 3, 0, 1, 3);
        setLayout(grid);
        setHat(0, 0);
    }

    void setHat(int x, int y) {
        auto setStyle = [&](const char *name, bool active) {
            QLabel *label = cells_[name];
            if (std::strcmp(name, "center") == 0) {
                label->setStyleSheet(
                    active
                        ? "background-color: #d8b35a; border: 2px solid #705611; border-radius: 8px; font-size: 20px; font-weight: bold;"
                        : "background-color: #ece3c6; border: 1px solid #9b8f66; border-radius: 8px; font-size: 20px;"
                );
            } else {
                label->setStyleSheet(
                    active
                        ? "background-color: #2d6cdf; color: white; border: 2px solid #123a7a; border-radius: 8px; font-size: 20px; font-weight: bold;"
                        : "background-color: #d8dde3; border: 1px solid #7d8691; border-radius: 8px; font-size: 20px;"
                );
            }
        };

        setStyle("center", true);
        setStyle("left", x < 0);
        setStyle("right", x > 0);
        setStyle("up", y > 0);
        setStyle("down", y < 0);
        coordLabel_->setText(QString("(%1, %2)").arg(x).arg(y));
    }

private:
    void addCell(QGridLayout *grid, const char *name, int row, int col, const QString &text) {
        auto *label = new QLabel(text);
        label->setAlignment(Qt::AlignCenter);
        label->setFixedSize(42, 34);
        cells_[name] = label;
        grid->addWidget(label, row, col);
    }

    QLabel *coordLabel_ = nullptr;
    std::map<std::string, QLabel *> cells_;
};

class JoystickWindow : public QWidget {
public:
    explicit JoystickWindow(GuiRuntime &runtime, QWidget *parent = nullptr) : QWidget(parent), runtime_(runtime) {
        setWindowTitle("Joystick Interface");
        setFixedSize(800, 600);
        setStyleSheet(
            "QWidget { background-color: #f4f1ea; color: #1f252b; font-size: 14px; }"
            "QLabel[section='true'] { font-size: 16px; font-weight: bold; color: #243447; padding-top: 6px; }"
            "QPushButton { background-color: #c9ced3; border: 1px solid #7d8691; border-radius: 6px; padding: 6px; }"
        );

        auto *layout = new QVBoxLayout();
        layout->setContentsMargins(18, 16, 18, 16);
        layout->setSpacing(12);

        connectionLabel_ = new QLabel();
        layout->addWidget(connectionLabel_);

        auto *axesLayout = new QVBoxLayout();
        auto *axesTitle = new QLabel("Axes / Thumbwheels");
        axesTitle->setProperty("section", "true");
        axesLayout->addWidget(axesTitle);

        const char *axisNames[] = {"X", "Y", "Thumb A", "Thumb B", "Thumb C"};
        for (int i = 0; i < JOYSTICK_AXIS_COUNT; ++i) {
            auto *row = new QHBoxLayout();
            auto *name = new QLabel(axisNames[i]);
            name->setFixedWidth(96);

            auto *bar = new AxisBarWidget();
            bar->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
            auto *value = new QLabel("+0%");
            value->setFixedWidth(60);
            value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

            axisBars_[i] = bar;
            axisValueLabels_[i] = value;
            row->addWidget(name);
            row->addWidget(bar);
            row->addWidget(value);
            axesLayout->addLayout(row);
        }
        layout->addLayout(axesLayout);

        auto *buttonsLayout = new QGridLayout();
        auto *buttonsTitle = new QLabel("Buttons / Triggers");
        buttonsTitle->setProperty("section", "true");
        buttonsLayout->addWidget(buttonsTitle, 0, 0, 1, 4);
        const char *buttonNames[JOYSTICK_BUTTON_COUNT] = {
            "Button 1", "Button 2", "Button 3", "Button 4", "Button 5",
            "Trigger Up", "Trigger Down", "Button 6", "Reserved 2", "Reserved 3", "Reserved 4"
        };
        for (int i = 0; i < JOYSTICK_BUTTON_COUNT; ++i) {
            auto *button = new QPushButton(buttonNames[i]);
            button->setFixedSize(92, 42);
            buttonWidgets_[i] = button;
            buttonsLayout->addWidget(button, (i / 4) + 1, i % 4);
        }
        layout->addLayout(buttonsLayout);

        auto *hatLayout = new QVBoxLayout();
        auto *hatTitle = new QLabel("Hat Switch");
        hatTitle->setProperty("section", "true");
        hatLayout->addWidget(hatTitle);
        hatLayout->addWidget(new QLabel("Hat 0"));
        hatWidget_ = new HatWidget();
        hatLayout->addWidget(hatWidget_);
        layout->addLayout(hatLayout);

        setLayout(layout);
        refresh();
    }

    void refresh() {
        const joystick_state_t &state = runtime_.state();

        connectionLabel_->setText(
            state.connected
                ? "Device status: connected"
                : "Device status: disconnected, retrying every 5 seconds"
        );
        connectionLabel_->setStyleSheet(
            state.connected
                ? "color: #1f6f43; font-weight: bold;"
                : "color: #9d3c2f; font-weight: bold;"
        );

        for (int i = 0; i < JOYSTICK_AXIS_COUNT; ++i) {
            axisBars_[i]->setValue(state.axes[i].normalized);
            axisValueLabels_[i]->setText(formatAxisValue(state.axes[i].normalized));
        }

        for (int i = 0; i < JOYSTICK_BUTTON_COUNT; ++i) {
            buttonWidgets_[i]->setStyleSheet(
                state.buttons[i]
                    ? "background-color: #1f6f43; color: white; border: 2px solid #0d4a28;"
                    : "background-color: #a8adb3; color: #101418; border: 1px solid #7d8691;"
            );
        }

        hatWidget_->setHat(state.hats[0].x, state.hats[0].y);
    }

protected:
    void closeEvent(QCloseEvent *event) override {
        runtime_.shutdown();
        event->accept();
    }

private:
    GuiRuntime &runtime_;
    QLabel *connectionLabel_ = nullptr;
    AxisBarWidget *axisBars_[JOYSTICK_AXIS_COUNT] = {};
    QLabel *axisValueLabels_[JOYSTICK_AXIS_COUNT] = {};
    QPushButton *buttonWidgets_[JOYSTICK_BUTTON_COUNT] = {};
    HatWidget *hatWidget_ = nullptr;
};

}  // namespace

int run_gui_app(int argc, char **argv, const app_config_t *config) {
    QApplication app(argc, argv);

    try {
        GuiRuntime runtime(config);
        JoystickWindow window(runtime);
        QTimer timer;

        QObject::connect(&timer, &QTimer::timeout, [&runtime, &window]() {
            runtime.poll();
            window.refresh();
        });

        timer.start(config->gui_refresh_ms);
        window.show();
        return app.exec();
    } catch (const std::exception &ex) {
        QMessageBox::critical(nullptr, "Joystick Interface", ex.what());
        return 1;
    }
}
#else
int run_gui_app(int argc, char **argv, const app_config_t *config) {
    (void)argc;
    (void)argv;
    (void)config;
    std::fprintf(stderr, "This build does not include Qt6 GUI support.\n");
    return 1;
}
#endif
