/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include <cstdint>
#include <memory>
#include <unordered_set>
#include <unistd.h>

#include <QAccessible>
#include <QApplication>
#include <QCommandLineParser>
#include <QEasingCurve>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QGuiApplication>
#include <QLibraryInfo>
#include <QLocale>
#include <QPropertyAnimation>
#include <QRegularExpression>
#include <QTimer>
#include <QtGlobal>

#include "autoviz/ui/app/preferences.hpp"
#include "autoviz/ui/theme/application.hpp"
#include "autoviz/ui/app/translation.hpp"
#include <glog/logging.h>

#include "autolink/common/global_data.hpp"
#include "autoviz/bridge/ws_options.hpp"
#include "autoviz/common/visualization_manager.hpp"
#include "autoviz/common/widget/foundation/motion_policy.hpp"
#include "autoviz/platform/opengl_setup.hpp"
#include "autoviz/ui/app/icon_loader.hpp"
#include "autoviz/ui/app/quit_signal.hpp"
#include "autoviz/ui/app/splash.hpp"
#include "autoviz/ui/frame.hpp"

namespace {

/**
 * Extra time granted to the normal close path (close fade + Ogre teardown)
 * before the smoke hook leaves with _exit(). Not user-visible.
 */
constexpr int kSmokeTeardownGraceMs = 1500;

QString defaultConfigPath() {
  // Prefer the session shipped with the binary (install / build tree) over the
  // process CWD. Otherwise launching from another directory silently starts
  // without the default session.
  const QString app_dir = QCoreApplication::applicationDirPath();
  const QStringList roots{
      app_dir,
      QDir(app_dir).filePath(QStringLiteral("..")),
      QDir(app_dir).filePath(QStringLiteral("../..")),
      // install layout: <prefix>/bin/autoviz + <prefix>/share/autonomy/autoviz
      QDir(app_dir).filePath(QStringLiteral("../share/autonomy/autoviz")),
      QDir(app_dir).filePath(QStringLiteral("../share/autoviz")),
      QDir(app_dir).filePath(QStringLiteral("../../share/autonomy/autoviz")),
      // build tree: build/autonomy/bin/autoviz + src/autonomy/autoviz/config
      QDir(app_dir).filePath(QStringLiteral("../../../src/autonomy/autoviz")),
  };
  for (const QString& root : roots) {
    const QString shipped = QDir(root).filePath(QStringLiteral("default.autoviz"));
    if (QFile::exists(shipped)) {
      return shipped;
    }
    const QString nested =
        QDir(root).filePath(QStringLiteral("config/default.autoviz"));
    if (QFile::exists(nested)) {
      return nested;
    }
  }
  return QStringLiteral("config/default.autoviz");
}

}  // namespace

int main(int argc, char** argv) {
  autoviz::platform::configureOpenGLDefaults();
  // Qt6 accessibility walks widget trees during activate/geometry/hide.
  // With WA_NativeWindow Ogre + mosaic docks this UAF/SEGVs right after
  // RenderSystem ready (QAccessibleCache / getOpaqueChildren / topLevelWidgets).
  // Opt-out before QApplication constructs the a11y bridge.
  qputenv("QT_ACCESSIBILITY", "0");
  qputenv("QT_LINUX_ACCESSIBILITY_ALWAYS_ON", "0");
  QApplication app(argc, argv);
  QAccessible::setActive(false);
  // Keep false until the main frame is shown — destroying the splash must not
  // quit the app (quitOnLastWindowClosed default) before exec() paints Ogre.
  app.setQuitOnLastWindowClosed(false);
  app.setApplicationName(QStringLiteral("Autoviz"));
  app.setApplicationDisplayName(QStringLiteral("Aviz"));
  app.setOrganizationName(QStringLiteral("Autonomy"));
  QGuiApplication::setDesktopFileName(
      QStringLiteral("org.autonomy.autoviz"));
  const QIcon app_icon = autoviz::IconLoader::applicationIcon();
  if (!app_icon.isNull()) {
    app.setWindowIcon(app_icon);
  }

  const autoviz::AppUiPreferences ui_preferences = autoviz::LoadAppUiPreferences();
  autoviz::InstallAppTranslations(app, ui_preferences.language_code);
  autoviz::ApplyUiTheme(ui_preferences.theme_mode, ui_preferences.accent_color,
                        app);

  QCommandLineParser parser;
  parser.setApplicationDescription(
      QStringLiteral("Autonomy 3D visualizer"));
  parser.addHelpOption();
  QCommandLineOption config_option(
      QStringList{QStringLiteral("config"), QStringLiteral("c")},
      QStringLiteral("Load session config (.autoviz)"),
      QStringLiteral("file"));
  parser.addOption(config_option);
  QCommandLineOption splash_option(
      QStringList{QStringLiteral("splash-screen"), QStringLiteral("s")},
      QStringLiteral("Splash screen image (empty path disables)"),
      QStringLiteral("splash_path"));
  parser.addOption(splash_option);
  parser.addPositionalArgument(
      QStringLiteral("files"),
      QStringLiteral(
          "Optional session config (.autoviz) and/or Autolink record "
          "(.record/.bag/.mcap) to open and play"),
      QStringLiteral("[files...]"));
  QCommandLineOption no_ws_option(
      QStringLiteral("no-ws"),
      QStringLiteral("Disable the embedded WebSocket server"));
  parser.addOption(no_ws_option);
  QCommandLineOption ws_host_option(
      QStringLiteral("ws-host"),
      QStringLiteral(
          "WebSocket bind address (default 127.0.0.1; use 0.0.0.0 for LAN)"),
      QStringLiteral("host"), QStringLiteral("127.0.0.1"));
  parser.addOption(ws_host_option);
  QCommandLineOption ws_port_option(
      QStringLiteral("ws-port"),
      QStringLiteral("WebSocket port (0 disables)"),
      QStringLiteral("port"), QStringLiteral("8765"));
  parser.addOption(ws_port_option);
  QCommandLineOption bridge_url_option(
      QStringLiteral("bridge-url"), QStringLiteral("Use a remote Autolink Bridge"),
      QStringLiteral("ws-or-wss-url"));
  parser.addOption(bridge_url_option);
  QCommandLineOption bridge_token_option(
      QStringLiteral("bridge-token-file"), QStringLiteral("Read the Bridge bearer token from a file"),
      QStringLiteral("file"));
  parser.addOption(bridge_token_option);
  const QCommandLineOption bridge_latest_option(
      QStringLiteral("bridge-latest-topic"),
      QStringLiteral(
          "Keep only the latest queued sample for this remote topic (repeatable)"),
      QStringLiteral("topic"));
  parser.addOption(bridge_latest_option);
  parser.process(app);

  QUrl bridge_url;
  QByteArray bridge_token;
  std::unordered_set<std::string> bridge_latest_topics;
  if (parser.isSet(bridge_url_option)) {
    bridge_url = QUrl(parser.value(bridge_url_option), QUrl::StrictMode);
    const auto scheme = bridge_url.scheme();
    if (!bridge_url.isValid() || bridge_url.host().isEmpty() ||
        (scheme != "ws" && scheme != "wss") || !bridge_url.userInfo().isEmpty() ||
        bridge_url.hasQuery() || bridge_url.hasFragment() ||
        (!bridge_url.path().isEmpty() && bridge_url.path() != "/")) {
      LOG(ERROR) << "--bridge-url must be a ws:// or wss:// endpoint at /";
      return 2;
    }
  }
  if (parser.isSet(bridge_token_option)) {
    const auto host = bridge_url.host();
    if (bridge_url.isEmpty() || (bridge_url.scheme() != "wss" &&
        host != "127.0.0.1" && host != "::1" && host != "localhost")) {
      LOG(ERROR) << "--bridge-token-file requires a WSS or loopback Bridge URL";
      return 2;
    }
    QFile token_file(parser.value(bridge_token_option));
    if (token_file.open(QIODevice::ReadOnly)) {
      bridge_token = token_file.readLine(515);
      if (bridge_token.endsWith('\n')) bridge_token.chop(1);
      if (bridge_token.endsWith('\r')) bridge_token.chop(1);
    }
    const QRegularExpression format(QStringLiteral("\\A[A-Za-z0-9_.~+/=\\-]{16,512}\\z"));
    if (!format.match(QString::fromLatin1(bridge_token)).hasMatch()) {
      LOG(ERROR) << "Cannot read a valid Bridge token";
      return 2;
    }
  }
  if (parser.isSet(bridge_latest_option)) {
    if (bridge_url.isEmpty()) {
      LOG(ERROR) << "--bridge-latest-topic requires --bridge-url";
      return 2;
    }
    for (const auto& topic : parser.values(bridge_latest_option)) {
      if (topic.trimmed().isEmpty()) {
        LOG(ERROR) << "--bridge-latest-topic requires a non-empty topic name";
        return 2;
      }
      bridge_latest_topics.insert(
          autolink::common::GlobalData::CanonicalChannelName(topic.toStdString()));
    }
  }

  QString splash_path;
  bool show_splash = true;
  if (parser.isSet(splash_option)) {
    splash_path = parser.value(splash_option);
    show_splash = !splash_path.isEmpty();
  } else {
    splash_path = QStringLiteral(":/autoviz/images/splash.png");
  }

  std::unique_ptr<autoviz::SplashScreen> splash;
  if (show_splash) {
    splash = autoviz::SplashScreen::create(splash_path);
    if (splash == nullptr) {
      // Dev fallback when resources are stale / path missing.
      const QString local =
          QFileInfo(QStringLiteral("autoviz/resources/images/splash.png"))
              .absoluteFilePath();
      if (QFile::exists(local)) {
        splash = autoviz::SplashScreen::create(local);
      }
    }
    if (splash != nullptr) {
      if (!app_icon.isNull()) {
        splash->setWindowIcon(app_icon);
      }
      const int splash_in_ms =
          autoviz::widget::MotionPolicy::ResolveDuration(280);
      if (splash_in_ms > 0) {
        splash->setWindowOpacity(0.0);
      }
      splash->show();
      splash->raise();
      // Force an immediate paint before heavy init (Qt docs). Do not call
      // activateWindow() — splash is intentionally non-activating on X11.
      splash->repaint();
      if (splash_in_ms > 0) {
        auto* fade_in = new QPropertyAnimation(
            splash.get(), QByteArrayLiteral("windowOpacity"));
        fade_in->setDuration(splash_in_ms);
        fade_in->setStartValue(0.0);
        fade_in->setEndValue(1.0);
        fade_in->setEasingCurve(QEasingCurve::OutCubic);
        fade_in->start(QAbstractAnimation::DeleteWhenStopped);
      }
      splash->showStatusFor(QStringLiteral("Initializing"));
    } else {
      LOG(WARNING) << "Splash image failed to load: "
                   << splash_path.toStdString();
    }
  }

  auto manager = std::make_shared<autoviz::common::VisualizationManager>();
  autoviz::bridge::WsServerOptions ws_options;
  ws_options.enabled = !parser.isSet(no_ws_option);
  ws_options.host = parser.value(ws_host_option).toStdString();
  bool port_ok = false;
  const int ws_port = parser.value(ws_port_option).toInt(&port_ok);
  if (port_ok && ws_port >= 0 && ws_port <= 65535) {
    ws_options.port = static_cast<uint16_t>(ws_port);
  }
  if (ws_options.port == 0) {
    ws_options.enabled = false;
  }
  manager->setWsServerOptions(std::move(ws_options));
  manager->setRemoteBridge(std::move(bridge_url), std::move(bridge_token),
                           std::move(bridge_latest_topics));
  if (splash != nullptr) {
    splash->showStatusFor(QStringLiteral("Initializing"));
  }
  if (!manager->initialize(argv[0])) {
    LOG(ERROR) << "Failed to start Autoviz.";
    return 1;
  }

  QString config_path = parser.value(config_option);
  QStringList record_paths;
  const QStringList positional = parser.positionalArguments();
  for (const QString& argument : positional) {
    const QString suffix = QFileInfo(argument).suffix().toLower();
    if (suffix == QLatin1String("autoviz") || suffix == QLatin1String("yaml") ||
        suffix == QLatin1String("rviz")) {
      if (config_path.isEmpty()) {
        config_path = argument;
      }
      continue;
    }
    record_paths.push_back(argument);
  }
  if (config_path.isEmpty()) {
    config_path = defaultConfigPath();
  }

  if (splash != nullptr) {
    // showStatus only — avoid showStatusFor/waitMs processEvents while the
    // heavy VisualizationFrame / Ogre path is about to run.
    splash->showStatus(QStringLiteral("Loading UI"));
  }
  int code = 0;
  {
    // Frame must be destroyed before manager shutdown: panels/GL still use it.
    autoviz::VisualizationFrame frame(manager);
    if (splash != nullptr) {
      splash->showStatus(QStringLiteral("Loading config"));
    }
    if (QFile::exists(config_path)) {
      frame.loadConfig(config_path);
    }

    // Cross-fade splash → main window. Avoid QSplashScreen::finish(main):
    // that path activates the main window and has SEGV'd in topLevelWidgets
    // under Docker/X11.
    const int handoff_ms =
        autoviz::widget::MotionPolicy::ResolveDuration(480);
    if (handoff_ms > 0) {
      frame.setWindowOpacity(0.0);
    }
    frame.applyStartupWindowState();
    app.setQuitOnLastWindowClosed(true);

    if (splash != nullptr) {
      splash->finish();
      if (handoff_ms <= 0) {
        splash->hide();
        splash.reset();
        frame.setWindowOpacity(1.0);
      } else {
        autoviz::SplashScreen* splash_raw = splash.release();
        auto* fade_splash = new QPropertyAnimation(
            splash_raw, QByteArrayLiteral("windowOpacity"));
        fade_splash->setDuration(handoff_ms);
        fade_splash->setStartValue(splash_raw->windowOpacity());
        fade_splash->setEndValue(0.0);
        fade_splash->setEasingCurve(QEasingCurve::InCubic);
        QObject::connect(fade_splash, &QPropertyAnimation::finished, splash_raw,
                         [splash_raw]() {
                           splash_raw->hide();
                           splash_raw->deleteLater();
                         });
        fade_splash->start(QAbstractAnimation::DeleteWhenStopped);

        auto* fade_frame = new QPropertyAnimation(
            &frame, QByteArrayLiteral("windowOpacity"));
        fade_frame->setDuration(handoff_ms);
        fade_frame->setStartValue(0.0);
        fade_frame->setEndValue(1.0);
        fade_frame->setEasingCurve(QEasingCurve::OutCubic);
        fade_frame->start(QAbstractAnimation::DeleteWhenStopped);
      }
    } else if (handoff_ms > 0) {
      auto* fade_frame =
          new QPropertyAnimation(&frame, QByteArrayLiteral("windowOpacity"));
      fade_frame->setDuration(handoff_ms);
      fade_frame->setStartValue(0.0);
      fade_frame->setEndValue(1.0);
      fade_frame->setEasingCurve(QEasingCurve::OutCubic);
      fade_frame->start(QAbstractAnimation::DeleteWhenStopped);
    }

    // Ctrl+C / SIGTERM → main-window closeEvent (GLX teardown), not a raw
    // Autolink state flip that leaves Qt tearing down WA_PaintOnScreen widgets.
    autoviz::InstallQuitSignalHandler(&frame);

    if (!record_paths.isEmpty()) {
      const QString record_path = record_paths.front();
      QTimer::singleShot(0, &frame, [record_path, &frame]() {
        frame.openRecordFile(record_path);
      });
    }

    const int smoke_ms = qEnvironmentVariableIntValue("AUTOVIZ_SMOKE_QUIT_MS");
    if (smoke_ms > 0) {
      // Close the main window (runs closeEvent / Ogre teardown) rather than
      // QCoreApplication::quit → closeAllWindows, which races GLX hideChildren.
      QTimer::singleShot(smoke_ms, &frame, &QWidget::close);
      // Headless CI guard: close() can be ignored by the startup grace gate or
      // stall in the close fade, which left smoke runs hanging until timeout.
      // Give the normal teardown a fixed budget, then leave hard.
      QTimer::singleShot(smoke_ms + kSmokeTeardownGraceMs, []() { _exit(0); });
    }
    code = app.exec();
  }
  manager->shutdown();
  // Autolink Clear() restores glog loggers; avoid ShutdownGoogleLogging here —
  // it races with glog static destructors and can SIGSEGV on exit.
  //
  // Ogre/GLX is released in VisualizationFrame::closeEvent via
  // RenderSystem::destroyInstance(). Returning from main still runs GL
  // client-library __cxa_finalize (any vendor) which can abort or SIGSEGV
  // after a clean Autoviz teardown — exit here once our shutdown finished.
  // Default GL in Docker is Mesa (platform/opengl_setup), not a GPU vendor.
  _exit(code);
}
