/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

/**
 * @file teleop_hud_overlay.hpp
 * @brief Circular always-on-top Teleop stick. Drag anywhere except the knob.
 *
 * Independent top-level Tool window (no mosaic snap, no parent clip). Stays
 * above every Autoviz panel while the app is focused; drops Stay-On-Top and
 * lowers when Autoviz goes to the background. Esc or the panel HUD button
 * docks it back.
 *
 * @see TeleopPanel
 * @see TeleopControlWidget
 */

#pragma once

#include <QPoint>
#include <QPointer>
#include <QRect>
#include <QWidget>

class QCloseEvent;
class QKeyEvent;
class QMouseEvent;
class QPaintEvent;
class QResizeEvent;
class QShowEvent;
class QVBoxLayout;
class QWheelEvent;

namespace autoviz {
namespace teleop {

/**
 * @class TeleopHudOverlay
 * @brief Frameless circular HUD that hosts the teleop stick.
 *
 * Left-drag the knob to drive. Left-drag anywhere else (or right-drag) to
 * move the overlay. Mouse wheel changes opacity.
 */
class TeleopHudOverlay : public QWidget {
  Q_OBJECT

 public:
  /**
   * @brief Creates an unparented Tool window grouped with @p owner.
   *
   * @param owner Autoviz main window used as the transient parent (not the
   *        Qt widget parent — parenting would clip / punch through X11).
   */
  explicit TeleopHudOverlay(QWidget* owner = nullptr);

  /** @brief Updates the Autoviz window used as the transient parent. */
  void setOwner(QWidget* owner);

  void setControl(QWidget* control);
  QWidget* takeControl();
  QWidget* control() const { return control_; }

  void setOpacity(double opacity);
  double opacity() const { return opacity_; }

  /**
   * @brief Stacks above Autoviz panels while the app is active.
   *
   * @param active @c true while Autoviz is the foreground application.
   */
  void setStackedAboveApp(bool active);

  void placeDefault(QWidget* relative);
  bool applyGeometryIfOnScreen(const QRect& geometry);
  static bool geometryOnScreen(const QRect& geometry);

 signals:
  void closeRequested();
  void opacityChanged(double opacity);
  void geometryChanged();

 protected:
  void paintEvent(QPaintEvent* event) override;
  void closeEvent(QCloseEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void showEvent(QShowEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  void beginDrag(const QPoint& global_pos);
  void endDrag();
  void applyTransientParent();
  void applyDiscMask();

  QPointer<QWidget> owner_;
  QWidget* host_ = nullptr;
  QVBoxLayout* host_layout_ = nullptr;
  QWidget* control_ = nullptr;

  double opacity_ = 0.92;
  bool dragging_ = false;
  QPoint drag_offset_;
};

}  // namespace teleop
}  // namespace autoviz
