// #ifndef USE_QT
// #define USE_QT 1
// #endif

#include <atomic>
#include <csignal>
#include <iostream>
#include <memory>
#include <string>

#if USE_QT
#include <algorithm>
#include <array>
#include <cmath>
#include <thread>

#include <QApplication>
#include <QCloseEvent>
#include <QColor>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMetaObject>
#include <QMouseEvent>
#include <QPainter>
#include <QPaintEvent>
#include <QPen>
#include <QPoint>
#include <QPointF>
#include <QPolygonF>
#include <QPushButton>
#include <QSizePolicy>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QWidget>
#endif

#include "utility/tools.h"
#include "utility/logger.h"
#include "utility/cxxopts.hpp"
#include "config/BaseRobotConfig.h"
#include "tasks/utils/mocap/MocapMsgSubscriber.h"

std::shared_ptr<BaseRobotConfig> config = nullptr;
std::atomic<bool> g_running{true};

namespace {

constexpr std::size_t kPoseJointCount = 15;
constexpr std::size_t kXyzValueCount = kPoseJointCount * 3;
constexpr std::size_t kQuaternionValueCount = kPoseJointCount * 4;

void HandleSignal(int) { g_running.store(false); }

#if USE_QT
using Quat = std::array<double, 4>;  // w, x, y, z

Quat NormalizeQuaternion(const Quat& input) {
    const double length_squared = input[0] * input[0] + input[1] * input[1] + input[2] * input[2] + input[3] * input[3];
    if (length_squared <= 1.0e-16) { return {1.0, 0.0, 0.0, 0.0}; }
    const double inverse_length = 1.0 / std::sqrt(length_squared);
    return {input[0] * inverse_length, input[1] * inverse_length, input[2] * inverse_length, input[3] * inverse_length};
}

enum class PoseViewMode { PointsOnly, OrientationAxes };

class PoseVisualizationWidget final : public QWidget {
public:
    explicit PoseVisualizationWidget(QWidget* parent = nullptr) : QWidget(parent) {
        setMinimumSize(900, 720);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        setCursor(Qt::OpenHandCursor);
        setMouseTracking(true);
    }

    void SetFrame(const MocapUE_Msg& frame) { frame_ = frame; has_frame_ = true; update(); }
    void SetViewMode(PoseViewMode mode) { mode_ = mode; update(); }
    PoseViewMode ViewMode() const { return mode_; }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(8, 13, 24));

        if (!has_frame_) {
            painter.setPen(QColor(148, 163, 184));
            painter.drawText(rect().adjusted(18, 18, -18, -18), Qt::AlignLeft | Qt::AlignTop, QStringLiteral("等待第一帧 Mocap 数据…"));
            return;
        }

        V3 minimum{1.0e30, 1.0e30, 1.0e30};
        V3 maximum{-1.0e30, -1.0e30, -1.0e30};
        for (std::size_t joint = 0; joint < kPoseJointCount; ++joint) {
            const V3 position = Position(joint);
            minimum.x = std::min(minimum.x, position.x);
            minimum.y = std::min(minimum.y, position.y);
            minimum.z = std::min(minimum.z, position.z);
            maximum.x = std::max(maximum.x, position.x);
            maximum.y = std::max(maximum.y, position.y);
            maximum.z = std::max(maximum.z, position.z);
        }

        const V3 center{(minimum.x + maximum.x) * 0.5, (minimum.y + maximum.y) * 0.5, (minimum.z + maximum.z) * 0.5};
        const double dx = maximum.x - minimum.x;
        const double dy = maximum.y - minimum.y;
        const double dz = maximum.z - minimum.z;
        const double radius = std::max(0.05, std::sqrt(dx * dx + dy * dy + dz * dz) * 0.62);
        const double axis_length = std::max(0.03, radius * 0.16);
        const Projection projection{center, view_yaw_, view_pitch_, 0.84 * static_cast<double>(std::min(width(), height())) / (2.0 * radius) * zoom_, width() * 0.5, height() * 0.5};

        DrawRoom(painter, projection, minimum, maximum, center, radius);

        struct DrawJoint { std::size_t index = 0; double depth = 0.0; };
        std::array<DrawJoint, kPoseJointCount> ordered{};
        for (std::size_t joint = 0; joint < kPoseJointCount; ++joint) { ordered[joint] = {joint, Depth(Position(joint), projection)}; }
        std::sort(ordered.begin(), ordered.end(), [](const DrawJoint& lhs, const DrawJoint& rhs) { return lhs.depth < rhs.depth; });

        for (const DrawJoint& item : ordered) {
            const V3 position = Position(item.index);
            if (mode_ == PoseViewMode::OrientationAxes) {
                const Quat orientation = Orientation(item.index);
                DrawPoseAxis(painter, projection, position, orientation, V3{axis_length, 0.0, 0.0}, QColor(255, 91, 91));
                DrawPoseAxis(painter, projection, position, orientation, V3{0.0, axis_length, 0.0}, QColor(81, 227, 123));
                DrawPoseAxis(painter, projection, position, orientation, V3{0.0, 0.0, axis_length}, QColor(91, 156, 255));
            } else {
                const QPointF point = Project(position, projection);
                painter.setPen(Qt::NoPen);
                painter.setBrush(QColor(255, 59, 59));
                painter.drawEllipse(point, 5.0, 5.0);
            }
        }

        painter.setPen(QColor(148, 163, 184));
        painter.drawText(QRectF(14.0, height() - 28.0, width() - 28.0, 20.0), mode_ == PoseViewMode::PointsOnly ? QStringLiteral("模式：仅红点 · 左键拖动旋转 · 滚轮缩放") : QStringLiteral("模式：仅局部姿态轴 · 左键拖动旋转 · 滚轮缩放"));
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event != nullptr && event->button() == Qt::LeftButton) {
            dragging_ = true;
            drag_start_ = event->pos();
            drag_start_yaw_ = view_yaw_;
            drag_start_pitch_ = view_pitch_;
            setCursor(Qt::ClosedHandCursor);
            event->accept();
            return;
        }
        QWidget::mousePressEvent(event);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (dragging_ && event != nullptr) {
            const QPoint delta = event->pos() - drag_start_;
            view_yaw_ = drag_start_yaw_ + static_cast<double>(delta.x()) * 0.008;
            view_pitch_ = std::max(-1.25, std::min(1.25, drag_start_pitch_ + static_cast<double>(delta.y()) * 0.008));
            update();
            event->accept();
            return;
        }
        QWidget::mouseMoveEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event != nullptr && event->button() == Qt::LeftButton && dragging_) {
            dragging_ = false;
            setCursor(Qt::OpenHandCursor);
            event->accept();
            return;
        }
        QWidget::mouseReleaseEvent(event);
    }

    void wheelEvent(QWheelEvent* event) override {
        if (event == nullptr) return;
        const int delta = event->angleDelta().y();
        if (delta != 0) {
            zoom_ *= std::exp(static_cast<double>(delta) * 0.0015);
            zoom_ = std::max(0.35, std::min(4.0, zoom_));
            update();
        }
        event->accept();
    }

private:
    struct V3 { double x = 0.0; double y = 0.0; double z = 0.0; };
    struct Projection { V3 center; double yaw = 0.0; double pitch = 0.0; double scale = 1.0; double screen_x = 0.0; double screen_y = 0.0; };

    V3 Position(std::size_t joint) const {
        const std::size_t xyz = joint * 3;
        return {frame_.xyz[xyz], frame_.xyz[xyz + 1], frame_.xyz[xyz + 2]};
    }

    Quat Orientation(std::size_t joint) const {
        const std::size_t wxyz = joint * 4;
        return NormalizeQuaternion({frame_.wxyz[wxyz], frame_.wxyz[wxyz + 1], frame_.wxyz[wxyz + 2], frame_.wxyz[wxyz + 3]});
    }

    static V3 RotateByQuaternion(const Quat& input, const V3& value) {
        const Quat q = NormalizeQuaternion(input);
        const V3 qv{q[1], q[2], q[3]};
        const V3 t{2.0 * (qv.y * value.z - qv.z * value.y), 2.0 * (qv.z * value.x - qv.x * value.z), 2.0 * (qv.x * value.y - qv.y * value.x)};
        return {value.x + q[0] * t.x + (qv.y * t.z - qv.z * t.y), value.y + q[0] * t.y + (qv.z * t.x - qv.x * t.z), value.z + q[0] * t.z + (qv.x * t.y - qv.y * t.x)};
    }

    static QPointF Project(const V3& point, const Projection& projection) {
        const double dx = point.x - projection.center.x;
        const double dy = point.y - projection.center.y;
        const double dz = point.z - projection.center.z;
        const double cosine_yaw = std::cos(projection.yaw);
        const double sine_yaw = std::sin(projection.yaw);
        const double cosine_pitch = std::cos(projection.pitch);
        const double sine_pitch = std::sin(projection.pitch);
        const double horizontal = cosine_yaw * dx - sine_yaw * dy;
        const double yawed_depth = sine_yaw * dx + cosine_yaw * dy;
        const double vertical = -sine_pitch * yawed_depth + cosine_pitch * dz;
        return {projection.screen_x + horizontal * projection.scale, projection.screen_y - vertical * projection.scale};
    }

    static double Depth(const V3& point, const Projection& projection) {
        const double dx = point.x - projection.center.x;
        const double dy = point.y - projection.center.y;
        const double dz = point.z - projection.center.z;
        const double yawed_depth = std::sin(projection.yaw) * dx + std::cos(projection.yaw) * dy;
        return std::cos(projection.pitch) * yawed_depth + std::sin(projection.pitch) * dz;
    }

    static void DrawLine(QPainter& painter, const QPointF& begin, const QPointF& end, const QColor& color, double width) {
        painter.setPen(QPen(color, width, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(begin, end);
    }

    static void DrawSurface(QPainter& painter, const Projection& projection, const std::array<V3, 4>& corners, const QColor& fill, const QColor& outline) {
        QPolygonF polygon;
        for (const V3& corner : corners) { polygon << Project(corner, projection); }
        painter.setPen(QPen(outline, 1.0));
        painter.setBrush(fill);
        painter.drawPolygon(polygon);
    }

    static void DrawRoom(QPainter& painter, const Projection& projection, const V3& minimum, const V3& maximum, const V3& center, double radius) {
        const double half = std::max(std::max(radius * 0.95, std::max(maximum.x - minimum.x, maximum.y - minimum.y) * 0.72), 0.15);
        const double x0 = center.x - half;
        const double x1 = center.x + half;
        const double y0 = center.y - half;
        const double y1 = center.y + half;
        const double floor_z = minimum.z - radius * 0.12;
        const double top_z = maximum.z + radius * 0.35;

        DrawSurface(painter, projection, {{{x0, y0, floor_z}, {x1, y0, floor_z}, {x1, y1, floor_z}, {x0, y1, floor_z}}}, QColor(30, 41, 59, 96), QColor(100, 116, 139, 90));
        DrawSurface(painter, projection, {{{x0, y1, floor_z}, {x1, y1, floor_z}, {x1, y1, top_z}, {x0, y1, top_z}}}, QColor(15, 23, 42, 76), QColor(100, 116, 139, 76));
        DrawSurface(painter, projection, {{{x0, y0, floor_z}, {x0, y1, floor_z}, {x0, y1, top_z}, {x0, y0, top_z}}}, QColor(15, 23, 42, 62), QColor(100, 116, 139, 66));

        constexpr int kDivisions = 12;
        for (int i = 0; i <= kDivisions; ++i) {
            const double t = static_cast<double>(i) / kDivisions;
            const double x = x0 + (x1 - x0) * t;
            const double y = y0 + (y1 - y0) * t;
            const double z = floor_z + (top_z - floor_z) * t;
            DrawLine(painter, Project({x, y0, floor_z}, projection), Project({x, y1, floor_z}, projection), QColor(100, 116, 139, 88), 1.0);
            DrawLine(painter, Project({x0, y, floor_z}, projection), Project({x1, y, floor_z}, projection), QColor(100, 116, 139, 88), 1.0);
            DrawLine(painter, Project({x, y1, floor_z}, projection), Project({x, y1, top_z}, projection), QColor(100, 116, 139, 72), 1.0);
            DrawLine(painter, Project({x0, y1, z}, projection), Project({x1, y1, z}, projection), QColor(100, 116, 139, 72), 1.0);
            DrawLine(painter, Project({x0, y, floor_z}, projection), Project({x0, y, top_z}, projection), QColor(100, 116, 139, 58), 1.0);
            DrawLine(painter, Project({x0, y0, z}, projection), Project({x0, y1, z}, projection), QColor(100, 116, 139, 58), 1.0);
        }
    }

    static void DrawPoseAxis(QPainter& painter, const Projection& projection, const V3& origin, const Quat& orientation, const V3& local_axis, const QColor& color) {
        const V3 rotated = RotateByQuaternion(orientation, local_axis);
        const V3 endpoint{origin.x + rotated.x, origin.y + rotated.y, origin.z + rotated.z};
        DrawLine(painter, Project(origin, projection), Project(endpoint, projection), color, 2.0);
    }

    MocapUE_Msg frame_{};
    bool has_frame_ = false;
    PoseViewMode mode_ = PoseViewMode::PointsOnly;
    double view_yaw_ = -0.72;
    double view_pitch_ = 0.48;
    double zoom_ = 1.0;
    bool dragging_ = false;
    QPoint drag_start_;
    double drag_start_yaw_ = 0.0;
    double drag_start_pitch_ = 0.0;
};

class MocapVisualizationWindow final : public QMainWindow {
public:
    explicit MocapVisualizationWindow(bool start_with_axes, QWidget* parent = nullptr) : QMainWindow(parent) {
        setWindowTitle(QStringLiteral("Mocap 15 点实时姿态"));
        resize(1180, 900);
        setMinimumSize(940, 820);

        auto* central = new QWidget(this);
        auto* root_layout = new QVBoxLayout(central);
        root_layout->setContentsMargins(12, 12, 12, 12);
        root_layout->setSpacing(10);

        auto* toolbar = new QHBoxLayout();
        mode_button_ = new QPushButton(central);
        fps_label_ = new QLabel(QStringLiteral("FPS：-"), central);
        timestamp_label_ = new QLabel(QStringLiteral("Timestamp：-"), central);
        toolbar->addWidget(mode_button_);
        toolbar->addSpacing(14);
        toolbar->addWidget(fps_label_);
        toolbar->addSpacing(14);
        toolbar->addWidget(timestamp_label_);
        toolbar->addStretch();

        pose_view_ = new PoseVisualizationWidget(central);
        root_layout->addLayout(toolbar);
        root_layout->addWidget(pose_view_, 1);
        setCentralWidget(central);

        const QString style = QStringLiteral(R"CSS(
            QMainWindow, QWidget {
                background: #0b1220;
                color: #f8fafc;
                font-size: 14px;
            }
            QPushButton {
                min-height: 38px;
                padding: 0 16px;
                border: 1px solid #334155;
                border-radius: 8px;
                background: #172033;
                color: #f8fafc;
                font-weight: 600;
            }
            QPushButton:hover { background: #24324a; }
            QLabel { color: #cbd5e1; }
        )CSS");
        setStyleSheet(style);

        pose_view_->SetViewMode(start_with_axes ? PoseViewMode::OrientationAxes : PoseViewMode::PointsOnly);
        RefreshModeButton();
        QObject::connect(mode_button_, &QPushButton::clicked, this, [this]() { pose_view_->SetViewMode(pose_view_->ViewMode() == PoseViewMode::PointsOnly ? PoseViewMode::OrientationAxes : PoseViewMode::PointsOnly); RefreshModeButton(); });
    }

    void SetFrame(const MocapUE_Msg& frame) {
        pose_view_->SetFrame(frame);
        fps_label_->setText(QStringLiteral("FPS：%1").arg(frame.fps, 0, 'f', 2));
        timestamp_label_->setText(QStringLiteral("Timestamp：%1").arg(static_cast<qulonglong>(frame.timestamp)));
    }

protected:
    void closeEvent(QCloseEvent* event) override { g_running.store(false); QMainWindow::closeEvent(event); }

private:
    void RefreshModeButton() { mode_button_->setText(pose_view_->ViewMode() == PoseViewMode::PointsOnly ? QStringLiteral("切换到姿态轴模式") : QStringLiteral("切换到红点模式")); }

    PoseVisualizationWidget* pose_view_ = nullptr;
    QPushButton* mode_button_ = nullptr;
    QLabel* fps_label_ = nullptr;
    QLabel* timestamp_label_ = nullptr;
};

#endif

void PrintMocapFrame(const MocapUE_Msg& msg) {
    std::cout << "======= Mocap Frame Received =======" << std::endl;
    std::cout << "fps: " << msg.fps << std::endl;
    std::cout << "timestamp: " << msg.timestamp << std::endl;

    std::cout << "xyz (45): [";
    for (std::size_t i = 0; i < kXyzValueCount; ++i) { std::cout << msg.xyz[i] << (i + 1 < kXyzValueCount ? ", " : "]\n"); }

    std::cout << "wxyz (60): [";
    for (std::size_t i = 0; i < kQuaternionValueCount; ++i) { std::cout << msg.wxyz[i] << (i + 1 < kQuaternionValueCount ? ", " : "]\n"); }

    const std::size_t finger_count = sizeof(msg.fingers) / sizeof(msg.fingers[0]);
    std::cout << "fingers (" << finger_count << "): [";
    for (std::size_t i = 0; i < finger_count; ++i) { std::cout << msg.fingers[i] << (i + 1 < finger_count ? ", " : "]\n"); }
}

int RunConsoleSubscriber(const std::shared_ptr<BaseRobotConfig>& robot_config) {
    MocapMsgSubscriber subscriber(robot_config, true, false, false);
    while (g_running.load()) {
        const MocapUE_Msg msg = subscriber.subscribeMsg();
        if (!g_running.load()) break;
        PrintMocapFrame(msg);
        dds_sleepfor(DDS_MSECS(20));
    }
    return 0;
}

#if USE_QT
int RunVisualSubscriber(int argc, char** argv, const std::shared_ptr<BaseRobotConfig>& robot_config, bool start_with_axes) {
    QApplication app(argc, argv);
    QApplication::setApplicationName(QStringLiteral("mocap_subscriber_visualizer"));
    app.setQuitOnLastWindowClosed(true);

    MocapVisualizationWindow window(start_with_axes);
    window.show();

    QObject::connect(&app, &QApplication::aboutToQuit, []() { g_running.store(false); });

    QTimer signal_timer;
    signal_timer.setInterval(100);
    QObject::connect(&signal_timer, &QTimer::timeout, &app, [&app]() { if (!g_running.load()) app.quit(); });
    signal_timer.start();

    std::thread subscriber_thread([robot_config, &window]() {
        MocapMsgSubscriber subscriber(robot_config, true, false, false);
        while (g_running.load()) {
            const MocapUE_Msg msg = subscriber.subscribeMsg();
            if (!g_running.load()) break;
            PrintMocapFrame(msg);
            QMetaObject::invokeMethod(&window, [&window, msg]() { window.SetFrame(msg); }, Qt::QueuedConnection);
            dds_sleepfor(DDS_MSECS(20));
        }
    });

    const int exit_code = app.exec();
    g_running.store(false);

    // subscribeMsg() 若为阻塞式接口，线程会在下一帧到达后退出。
    if (subscriber_thread.joinable()) subscriber_thread.join();
    return exit_code;
}
#endif


}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, HandleSignal);
    std::signal(SIGTERM, HandleSignal);

    ProgramOptions opts;
    const std::string exec_name = tools::getExecFileName(argv);
    cxxopts::Options options(exec_name, "Subscribe Mocap Data");
    tools::addCommonRobotOptions(options);
#if USE_QT
    options.add_options("Visualization")("visualize", "Open the Qt 15-point mocap visualization window", cxxopts::value<bool>()->default_value("false")->implicit_value("true"))("visualize-axes", "Start the Qt visualization in orientation-axis mode", cxxopts::value<bool>()->default_value("false")->implicit_value("true"));
#endif

    const auto result = options.parse(argc, argv);
    if (tools::handleCommonCliFlow(result, options)) return 0;
    if (!tools::getCommonOpts(opts, result)) return -1;

    config = tools::loadConfig(opts.config_name);
    if (!config) {
        FRC_CRITICAL("Failed to load config: " << opts.config_name);
        return -1;
    }
    tools::adjustConfigByOpts(config, opts);

#if USE_QT
    const bool visualize_axes = result["visualize-axes"].as<bool>();
    const bool visualize = result["visualize"].as<bool>() || visualize_axes;
    if (!visualize) { return RunConsoleSubscriber(config); }
    return RunVisualSubscriber(argc, argv, config, visualize_axes);
#else
    return RunConsoleSubscriber(config);
#endif
}