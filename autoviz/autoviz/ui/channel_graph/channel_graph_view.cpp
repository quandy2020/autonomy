/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/ui/channel_graph/channel_graph_view.hpp"
#include "autoviz/ui/theme/tokens.hpp"
#include "autoviz/ui/theme/style.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <numeric>
#include <unordered_map>
#include <vector>

#include <QBrush>
#include <QContextMenuEvent>
#include <QFont>
#include <QFontMetricsF>
#include <QGraphicsObject>
#include <QGraphicsScene>
#include <QGraphicsSceneHoverEvent>
#include <QLinearGradient>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPainterPathStroker>
#include <QPen>
#include <QPolygonF>
#include <QRadialGradient>
#include <QSet>
#include <QShowEvent>
#include <QStyle>
#include <QStyleOptionGraphicsItem>
#include <QTimer>
#include <QWheelEvent>

#include "autoviz/common/interaction/channel_stats_registry.hpp"

namespace autoviz {
namespace channel_graph {
namespace {

constexpr double kMinZoom = 0.15;
constexpr double kMaxZoom = 4.0;
/** Node: light surface card. Service: soft filled card. */
constexpr double kNodeWidthMin = 132.0;
constexpr double kNodeWidthMax = 210.0;
constexpr double kNodeHeight = 44.0;
constexpr double kNodeAvatar = 22.0;
constexpr double kChannelWidthMin = 280.0;
constexpr double kChannelWidthMax = 420.0;
constexpr double kChannelHeight = 46.0;
constexpr double kServiceWidthMin = 132.0;
constexpr double kServiceWidthMax = 210.0;
constexpr double kServiceHeight = 44.0;
constexpr double kCardRadius = 12.0;
constexpr double kNodeRadius = 14.0;
constexpr double kTextPadding = 10.0;
constexpr double kArrowLength = 11.0;
constexpr double kArrowWidth = 5.5;
constexpr double kConnectionSpread = 13.0;

enum class GraphVisualMode { kNormal, kEmphasized, kDimmed };

bool IsPubSubEdge(integration::GraphEdgeKind kind) {
  return kind == integration::GraphEdgeKind::kPublish ||
         kind == integration::GraphEdgeKind::kSubscribe;
}

bool IsServiceEdge(integration::GraphEdgeKind kind) {
  return kind == integration::GraphEdgeKind::kServiceServer ||
         kind == integration::GraphEdgeKind::kServiceClient;
}

/** Edges that show traveling-packet flow when a vertex is focused. */
bool IsAnimatedFlowEdge(integration::GraphEdgeKind kind) {
  return IsPubSubEdge(kind) || IsServiceEdge(kind);
}

/** Which edge kinds belong to a focused vertex of the given kind. */
bool IsFocusRelatedEdge(integration::GraphVertexKind focus_kind,
                        integration::GraphEdgeKind edge_kind) {
  switch (focus_kind) {
    case integration::GraphVertexKind::kNode:
    case integration::GraphVertexKind::kChannel:
      return IsPubSubEdge(edge_kind);
    case integration::GraphVertexKind::kService:
      return IsServiceEdge(edge_kind);
  }
  return false;
}

struct NodeLayoutSlot {
  std::string id;
  double preferred_y = 0.0;
  int pub_count = 0;
  int sub_count = 0;
};

double MedianOf(std::vector<double> values) {
  if (values.empty()) {
    return 0.0;
  }
  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  return values[values.size() / 2];
}

/** Pack nodes top-to-bottom with a minimum gap, biased toward preferred Y. */
std::vector<double> PackPreferredPositions(std::vector<double> preferred,
                                           double min_gap) {
  if (preferred.empty()) {
    return {};
  }
  std::vector<std::size_t> order(preferred.size());
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    return preferred[a] < preferred[b];
  });

  std::vector<double> packed(preferred.size(), 0.0);
  packed[order.front()] = preferred[order.front()];
  for (std::size_t i = 1; i < order.size(); ++i) {
    const std::size_t idx = order[i];
    const std::size_t prev = order[i - 1];
    packed[idx] = std::max(preferred[idx], packed[prev] + min_gap);
  }

  // Shift the packed column so its median stays near the preferred median.
  std::vector<double> preferred_sorted = preferred;
  std::vector<double> packed_sorted;
  packed_sorted.reserve(order.size());
  for (std::size_t idx : order) {
    packed_sorted.push_back(packed[idx]);
  }
  const double shift = MedianOf(std::move(preferred_sorted)) - MedianOf(std::move(packed_sorted));
  for (double& value : packed) {
    value += shift;
  }

  // Re-resolve collisions after the shift.
  for (std::size_t i = 1; i < order.size(); ++i) {
    const std::size_t idx = order[i];
    const std::size_t prev = order[i - 1];
    packed[idx] = std::max(packed[idx], packed[prev] + min_gap);
  }
  return packed;
}

ChannelGraphLayoutOptions ComputeAdaptiveLayoutOptions(
    int channel_count, int node_count, int service_count, int edge_count,
    double max_channel_half_width, double viewport_width,
    VertexArrangeMode channel_mode, VertexArrangeMode service_mode) {
  ChannelGraphLayoutOptions options;
  const int channels = std::max(channel_count, 0);
  const int services = std::max(service_count, 0);

  if (channel_mode == VertexArrangeMode::kColumn || channels <= 1) {
    options.channel_columns = 1;
    options.channel_rows = std::max(channels, 1);
  } else {
    // Prefer a readable height; wrap channels into multiple columns instead of
    // making one ultra-tall stack.
    const int target_channel_rows =
        channels <= 12
            ? std::max(channels, 1)
            : std::clamp(static_cast<int>(std::ceil(std::sqrt(channels * 2.2))),
                         10, 16);
    options.channel_columns = std::max(
        1, static_cast<int>(std::ceil(static_cast<double>(channels) /
                                      static_cast<double>(target_channel_rows))));
    options.channel_rows = static_cast<int>(
        std::ceil(static_cast<double>(channels) /
                  static_cast<double>(options.channel_columns)));
  }

  options.channel_row_gap = kChannelHeight + 32.0;
  options.node_row_gap = kNodeHeight + 36.0;
  options.section_gap = 260.0;

  const double channel_half =
      std::max(kChannelWidthMin * 0.5, max_channel_half_width);
  options.channel_col_gap = channel_half * 2.0 + 64.0;

  const double channel_block_width =
      (options.channel_columns - 1) * options.channel_col_gap;
  options.channel_block_left_x = -channel_block_width * 0.5;
  options.channel_block_right_x = channel_block_width * 0.5;
  options.channel_column_x = 0.0;

  const double side_lane =
      std::clamp(220.0 + node_count * 12.0 + edge_count * 0.15, 240.0, 420.0);
  options.writer_column_x =
      options.channel_block_left_x - channel_half - side_lane;
  options.reader_column_x =
      options.channel_block_right_x + channel_half + side_lane;
  options.both_writer_column_x =
      (options.writer_column_x + options.channel_block_left_x) * 0.5;
  options.both_reader_column_x =
      (options.reader_column_x + options.channel_block_right_x) * 0.5;

  // Services sit under the channel band.
  const double channel_band_height =
      std::max(0, options.channel_rows - 1) * options.channel_row_gap;
  options.service_origin_y = channel_band_height + options.section_gap;
  options.service_col_gap = kServiceWidthMax + 48.0;
  options.service_row_gap = kServiceHeight + 36.0;

  if (service_mode == VertexArrangeMode::kColumn || services <= 1) {
    options.service_columns = 1;
  } else {
    const double usable_width = std::max(
        viewport_width * 0.92,
        options.reader_column_x - options.writer_column_x + 200.0);
    const int max_service_cols_by_width = std::max(
        1, static_cast<int>(usable_width / options.service_col_gap));
    if (services <= 4) {
      options.service_columns = std::max(services, 1);
    } else {
      options.service_columns = std::clamp(
          static_cast<int>(std::ceil(std::sqrt(services * 1.35))), 3,
          std::min(8, max_service_cols_by_width));
    }
  }
  const double service_block_width =
      (options.service_columns - 1) * options.service_col_gap;
  options.service_origin_x = -service_block_width * 0.5;
  return options;
}

QPointF ChannelGridPosition(const ChannelGraphLayoutOptions& layout, int index) {
  const int cols = std::max(1, layout.channel_columns);
  const int col = index % cols;
  const int row = index / cols;
  return QPointF(layout.channel_block_left_x + col * layout.channel_col_gap,
                 row * layout.channel_row_gap);
}

QPointF ServiceGridPosition(const ChannelGraphLayoutOptions& layout, int index) {
  const int cols = std::max(1, layout.service_columns);
  const int col = index % cols;
  const int row = index / cols;
  return QPointF(layout.service_origin_x + col * layout.service_col_gap,
                 layout.service_origin_y + row * layout.service_row_gap);
}

/** Kind accents — node follows Shell; channel/service stay semantic. */
constexpr QRgb kChannelAccentRgb = 0xff7c3aed;  // violet
constexpr QRgb kServiceAccentRgb = 0xffef4444;  // red

QColor NodeAccentColor() { return theme::Shell().accent; }

/** Channel traffic bands for probe / stats coloring. */
enum class ActivityBand { kUnknown, kSilent, kLow, kHealthy };

constexpr double kSilentHzThreshold = 0.05;
constexpr double kLowHzThreshold = 2.0;

ActivityBand BandForHz(double hz, bool initialized) {
  if (!initialized) {
    return ActivityBand::kUnknown;
  }
  if (hz <= kSilentHzThreshold) {
    return ActivityBand::kSilent;
  }
  if (hz < kLowHzThreshold) {
    return ActivityBand::kLow;
  }
  return ActivityBand::kHealthy;
}

QColor ColorForActivityBand(ActivityBand band) {
  switch (band) {
    case ActivityBand::kUnknown:
      return QColor(0x94, 0xa3, 0xb8);  // slate-400
    case ActivityBand::kSilent:
      return QColor(0x64, 0x74, 0x8b);  // slate-500
    case ActivityBand::kLow:
      return QColor(0xd9, 0x77, 0x06);  // amber-600
    case ActivityBand::kHealthy:
      return QColor(0x05, 0x96, 0x69);  // emerald-600
  }
  return QColor(0x94, 0xa3, 0xb8);
}

QColor ColorForKind(integration::GraphVertexKind kind) {
  switch (kind) {
    case integration::GraphVertexKind::kNode:
      return NodeAccentColor();
    case integration::GraphVertexKind::kChannel:
      return QColor::fromRgba(kChannelAccentRgb);
    case integration::GraphVertexKind::kService:
      return QColor::fromRgba(kServiceAccentRgb);
  }
  return theme::Shell().disabled_text;
}

QColor ColorForEdge(integration::GraphEdgeKind kind) {
  switch (kind) {
    case integration::GraphEdgeKind::kPublish: {
      QColor c = NodeAccentColor();
      c.setAlpha(210);
      return c;
    }
    case integration::GraphEdgeKind::kSubscribe:
      return QColor(0x7c, 0x3a, 0xed, 210);
    case integration::GraphEdgeKind::kRelay: {
      QColor c = theme::Shell().secondary_text;
      c.setAlpha(190);
      return c;
    }
    case integration::GraphEdgeKind::kServiceServer:
      return QColor(0xef, 0x44, 0x44, 220);
    case integration::GraphEdgeKind::kServiceClient:
      return QColor(0xf9, 0x73, 0x16, 220);
  }
  QColor c = theme::Shell().disabled_text;
  c.setAlpha(180);
  return c;
}

Qt::PenStyle PenStyleForEdge(integration::GraphEdgeKind kind) {
  switch (kind) {
    case integration::GraphEdgeKind::kRelay:
      return Qt::DashLine;
    case integration::GraphEdgeKind::kServiceClient:
      return Qt::DotLine;
    default:
      return Qt::SolidLine;
  }
}

QString EdgeKindLabel(integration::GraphEdgeKind kind) {
  switch (kind) {
    case integration::GraphEdgeKind::kPublish:
      return QStringLiteral("pub");
    case integration::GraphEdgeKind::kSubscribe:
      return QStringLiteral("sub");
    case integration::GraphEdgeKind::kRelay:
      return QStringLiteral("relay");
    case integration::GraphEdgeKind::kServiceServer:
      return QStringLiteral("srv");
    case integration::GraphEdgeKind::kServiceClient:
      return QStringLiteral("cli");
  }
  return QString();
}

QString KindBadge(integration::GraphVertexKind kind) {
  switch (kind) {
    case integration::GraphVertexKind::kNode:
      return QStringLiteral("NODE");
    case integration::GraphVertexKind::kChannel:
      return QStringLiteral("CH");
    case integration::GraphVertexKind::kService:
      return QStringLiteral("SRV");
  }
  return QString();
}

QString ShortPathTail(const QString& path) {
  const int slash = path.lastIndexOf(QLatin1Char('/'));
  if (slash >= 0 && slash + 1 < path.size()) {
    return path.mid(slash + 1);
  }
  return path;
}

QString ShortTypeName(const QString& type_name) {
  if (type_name.isEmpty()) {
    return QString();
  }
  const int dot = type_name.lastIndexOf(QLatin1Char('.'));
  if (dot >= 0 && dot + 1 < type_name.size()) {
    return type_name.mid(dot + 1);
  }
  return ShortPathTail(type_name);
}

QString FormatChannelHz(double hz) {
  if (hz <= 0.0) {
    return QStringLiteral("— Hz");
  }
  if (hz >= 100.0) {
    return QString::number(hz, 'f', 0) + QStringLiteral(" Hz");
  }
  if (hz >= 10.0) {
    return QString::number(hz, 'f', 1) + QStringLiteral(" Hz");
  }
  return QString::number(hz, 'f', 2) + QStringLiteral(" Hz");
}

QFont MakeTitleFont() {
  QFont font;
  font.setPointSize(9);
  font.setBold(true);
  return font;
}

QFont MakeDetailFont() {
  QFont font;
  font.setPointSize(8);
  return font;
}

QFont MakeKindFont() {
  QFont font;
  font.setPointSize(7);
  font.setBold(true);
  return font;
}

QPainterPath CapsulePath(const QRectF& rect) {
  QPainterPath path;
  const double radius = rect.height() * 0.5;
  path.addRoundedRect(rect, radius, radius);
  return path;
}

QPainterPath RoundedCardPath(const QRectF& rect, double radius = kCardRadius) {
  QPainterPath path;
  path.addRoundedRect(rect, radius, radius);
  return path;
}

void DrawCardShadow(QPainter* painter, const QPainterPath& path) {
  painter->save();
  painter->setPen(Qt::NoPen);
  for (int i = 3; i >= 1; --i) {
    painter->setBrush(QColor(15, 23, 42, 6 + i * 7));
    painter->drawPath(path.translated(0.0, static_cast<double>(i) * 0.9));
  }
  painter->restore();
}

QPointF CubicBezierPoint(const QPointF& p0, const QPointF& p1, const QPointF& p2,
                         const QPointF& p3, double t) {
  const double u = 1.0 - t;
  const double uu = u * u;
  const double tt = t * t;
  return uu * u * p0 + 3.0 * uu * t * p1 + 3.0 * u * tt * p2 + tt * t * p3;
}

void DrawArrowHead(QPainter* painter, const QPointF& tip, const QPointF& direction,
                   const QColor& color) {
  const double length = std::hypot(direction.x(), direction.y());
  if (length < 0.001) {
    return;
  }
  const QPointF unit = direction / length;
  const QPointF ortho(-unit.y(), unit.x());
  const QPointF base = tip - unit * kArrowLength;
  QPolygonF head;
  head << tip << base + ortho * kArrowWidth << base - ortho * kArrowWidth;
  painter->setPen(Qt::NoPen);
  painter->setBrush(color);
  painter->drawPolygon(head);
}

class GraphEdgeItem;

/** Frosted column title chip (Writers / Channels / Readers / Services). */
class ColumnHeaderItem : public QGraphicsItem {
 public:
  ColumnHeaderItem(const QString& title, int count, const QColor& accent,
                   QGraphicsItem* parent = nullptr)
      : QGraphicsItem(parent), title_(title), count_(count), accent_(accent) {
    setZValue(-2);
    setFlag(QGraphicsItem::ItemIsSelectable, false);
    setFlag(QGraphicsItem::ItemIsMovable, false);
    setAcceptedMouseButtons(Qt::NoButton);
    rebuild();
  }

  QRectF boundingRect() const override {
    return bounds_.adjusted(-6.0, -6.0, 6.0, 8.0);
  }

  void paint(QPainter* painter, const QStyleOptionGraphicsItem*,
             QWidget*) override {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setRenderHint(QPainter::TextAntialiasing, true);

    const theme::ShellTokens shell = theme::Shell();
    QPainterPath card;
    card.addRoundedRect(bounds_, 14.0, 14.0);

    // Soft drop shadow.
    QColor shadow = shell.text;
    shadow.setAlpha(22);
    painter->setPen(Qt::NoPen);
    painter->setBrush(shadow);
    painter->drawPath(card.translated(0.0, 1.8));

    // Frosted plate + cool wash.
    QLinearGradient fill(bounds_.topLeft(), bounds_.bottomRight());
    QColor plate = shell.panel_bg;
    plate.setAlpha(qMax(plate.alpha(), 236));
    QColor deep = shell.panel_surface;
    deep.setAlpha(qMax(deep.alpha(), 245));
    fill.setColorAt(0.0, plate);
    fill.setColorAt(1.0, deep);
    painter->setBrush(fill);
    QColor rim = shell.panel_border;
    rim.setAlpha(qMax(rim.alpha(), 140));
    painter->setPen(QPen(rim, 1.0));
    painter->drawPath(card);

    QLinearGradient sheen(bounds_.topLeft(), bounds_.bottomLeft());
    QColor top_sheen(255, 255, 255, 120);
    sheen.setColorAt(0.0, top_sheen);
    sheen.setColorAt(1.0, QColor(255, 255, 255, 0));
    painter->setPen(Qt::NoPen);
    painter->setBrush(sheen);
    painter->drawRoundedRect(bounds_.adjusted(1.0, 1.0, -1.0, -bounds_.height() * 0.45),
                             12.0, 12.0);

    // Accent gem.
    const QRectF gem(bounds_.left() + 12.0,
                     bounds_.center().y() - 4.5, 9.0, 9.0);
    QRadialGradient gem_fill(gem.center(), 6.0);
    gem_fill.setColorAt(0.0, accent_.lighter(125));
    gem_fill.setColorAt(1.0, accent_);
    painter->setBrush(gem_fill);
    painter->setPen(Qt::NoPen);
    painter->drawEllipse(gem);

    painter->setFont(title_font_);
    painter->setPen(shell.text);
    painter->drawText(title_rect_, Qt::AlignVCenter | Qt::AlignLeft, title_);

    // Count capsule.
    QPainterPath pill;
    pill.addRoundedRect(count_rect_, 9.0, 9.0);
    QColor pill_fill = accent_;
    pill_fill.setAlpha(28);
    painter->setBrush(pill_fill);
    QColor pill_rim = accent_;
    pill_rim.setAlpha(90);
    painter->setPen(QPen(pill_rim, 1.0));
    painter->drawPath(pill);

    painter->setFont(count_font_);
    painter->setPen(accent_);
    painter->drawText(count_rect_, Qt::AlignCenter, count_text_);
  }

 private:
  void rebuild() {
    title_font_ = QFont();
    title_font_.setPointSizeF(11.5);
    title_font_.setWeight(QFont::DemiBold);
    title_font_.setLetterSpacing(QFont::AbsoluteSpacing, 0.4);

    count_font_ = QFont();
    count_font_.setPointSizeF(10.5);
    count_font_.setWeight(QFont::Bold);

    count_text_ = QString::number(std::max(0, count_));
    const QFontMetricsF title_fm(title_font_);
    const QFontMetricsF count_fm(count_font_);
    const double title_w = title_fm.horizontalAdvance(title_);
    const double count_w =
        std::max(22.0, count_fm.horizontalAdvance(count_text_) + 14.0);
    const double height = 32.0;
    const double width = 12.0 + 9.0 + 8.0 + title_w + 10.0 + count_w + 12.0;
    bounds_ = QRectF(-width * 0.5, -height * 0.5, width, height);
    title_rect_ = QRectF(bounds_.left() + 12.0 + 9.0 + 8.0, bounds_.top(),
                         title_w + 2.0, height);
    count_rect_ = QRectF(bounds_.right() - 12.0 - count_w,
                         bounds_.center().y() - 9.0, count_w, 18.0);
  }

  QString title_;
  int count_ = 0;
  QColor accent_;
  QString count_text_;
  QFont title_font_;
  QFont count_font_;
  QRectF bounds_;
  QRectF title_rect_;
  QRectF count_rect_;
};

class GraphVertexItem : public QGraphicsObject {
 public:
  GraphVertexItem(const QString& id, integration::GraphVertexKind kind,
                  const QString& label, const QString& detail,
                  QGraphicsItem* parent = nullptr)
      : QGraphicsObject(parent),
        id_(id),
        kind_(kind),
        full_label_(label),
        full_detail_(detail),
        kind_font_(MakeKindFont()),
        title_font_(MakeTitleFont()),
        detail_font_(MakeDetailFont()) {
    setFlags(QGraphicsItem::ItemIsMovable | QGraphicsItem::ItemIsSelectable |
             QGraphicsItem::ItemSendsGeometryChanges);
    setCursor(Qt::OpenHandCursor);
    setAcceptHoverEvents(true);
    layoutLabel();
    updateToolTip();
  }

  QString vertexId() const { return id_; }
  QString fullLabel() const { return full_label_; }
  QString fullDetail() const { return full_detail_; }
  integration::GraphVertexKind vertexKind() const { return kind_; }
  const std::vector<GraphEdgeItem*>& connectedEdges() const { return edges_; }

  void setVisualMode(GraphVisualMode mode) {
    if (visual_mode_ == mode) {
      return;
    }
    visual_mode_ = mode;
    update();
  }

  GraphVisualMode visualMode() const { return visual_mode_; }

  void setActivityHz(double hz) {
    if (kind_ != integration::GraphVertexKind::kChannel) {
      return;
    }
    if (std::abs(activity_hz_ - hz) < 0.01 && activity_initialized_) {
      return;
    }
    activity_hz_ = hz;
    activity_initialized_ = true;
    const QFontMetricsF detail_metrics(detail_font_);
    detail_text_ = detail_metrics.elidedText(
        FormatChannelHz(activity_hz_), Qt::ElideRight,
        static_cast<int>(detail_rect_.width()));
    updateToolTip();
    update();
  }

  double activityHz() const { return activity_hz_; }
  bool activityInitialized() const { return activity_initialized_; }
  ActivityBand activityBand() const {
    return BandForHz(activity_hz_, activity_initialized_);
  }

  QRectF boundingRect() const override {
    return content_rect_.adjusted(-6.0, -6.0, 6.0, 6.0);
  }

  QPainterPath shape() const override {
    if (kind_ == integration::GraphVertexKind::kChannel) {
      return CapsulePath(shape_rect_);
    }
    if (kind_ == integration::GraphVertexKind::kNode) {
      return RoundedCardPath(shape_rect_, kNodeRadius);
    }
    return RoundedCardPath(shape_rect_);
  }

  void paint(QPainter* painter, const QStyleOptionGraphicsItem* option,
             QWidget* widget) override {
    Q_UNUSED(widget);
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setRenderHint(QPainter::TextAntialiasing, true);
    if (visual_mode_ == GraphVisualMode::kDimmed) {
      painter->setOpacity(0.22);
    } else if (visual_mode_ == GraphVisualMode::kEmphasized) {
      painter->setOpacity(1.0);
    }

    const QColor fill = ColorForKind(kind_);
    const bool selected = option != nullptr && (option->state & QStyle::State_Selected);
    const bool hovered = option != nullptr && (option->state & QStyle::State_MouseOver);
    const bool emphasized = visual_mode_ == GraphVisualMode::kEmphasized;

    if (kind_ == integration::GraphVertexKind::kNode) {
      paintNodeCard(painter, fill, selected, hovered, emphasized);
    } else if (kind_ == integration::GraphVertexKind::kService) {
      paintServiceCard(painter, fill, selected, hovered, emphasized);
    } else {
      paintChannelCapsule(painter, fill, selected, hovered, emphasized);
    }

    if (selected || emphasized) {
      QPen highlight(NodeAccentColor(), emphasized ? 2.4 : 2.0);
      painter->setPen(highlight);
      painter->setBrush(Qt::NoBrush);
      painter->drawPath(shape());
    }
  }

  QPointF connectionPoint(const GraphVertexItem* other,
                        const GraphEdgeItem* via_edge) const;

  void setMoveNotifier(const std::function<void()>& notifier);

 protected:
  QVariant itemChange(GraphicsItemChange change, const QVariant& value) override;

 private:
  friend class GraphEdgeItem;

  void registerEdge(GraphEdgeItem* edge) { edges_.push_back(edge); }

  QString nodeInitial() const {
    const QString tail = ShortPathTail(full_label_);
    for (const QChar ch : tail) {
      if (ch.isLetterOrNumber()) {
        return QString(ch).toUpper();
      }
    }
    for (const QChar ch : full_label_) {
      if (ch.isLetterOrNumber()) {
        return QString(ch).toUpper();
      }
    }
    return QStringLiteral("N");
  }

  void paintNodeCard(QPainter* painter, const QColor& accent, bool selected,
                     bool hovered, bool emphasized) {
    const QPainterPath card = RoundedCardPath(shape_rect_, kNodeRadius);
    DrawCardShadow(painter, card);

    // One cyan family: surface / border / avatar all from Autoviz accent.
    const bool dark = theme::ShellIsDark();
    const QColor surface_top =
        dark ? (hovered || selected || emphasized ? QColor(0x3a, 0x3a, 0x3c)
                                                  : theme::Shell().panel_surface)
             : (hovered || selected || emphasized ? QColor(0xec, 0xfe, 0xff)
                                                  : QColor(0xff, 0xff, 0xff));
    const QColor surface_bot =
        dark ? (hovered || selected || emphasized ? theme::Shell().panel_cool
                                                  : theme::Shell().panel_bg)
             : (hovered || selected || emphasized ? QColor(0xcf, 0xfa, 0xfe)
                                                  : QColor(0xf0, 0xf9, 0xff));
    QLinearGradient surface(shape_rect_.topLeft(), shape_rect_.bottomLeft());
    surface.setColorAt(0.0, surface_top);
    surface.setColorAt(1.0, surface_bot);

    const QColor border_color =
        selected || emphasized
            ? accent
            : (dark ? theme::Shell().panel_border : QColor(0x67, 0xe8, 0xf9));
    painter->setPen(QPen(border_color, selected || emphasized ? 1.8 : 1.3));
    painter->setBrush(surface);
    painter->drawPath(card);

    const QPointF avatar_c(shape_rect_.left() + 10.0 + kNodeAvatar * 0.5,
                           shape_rect_.center().y());
    painter->setPen(Qt::NoPen);
    painter->setBrush(accent);
    painter->drawEllipse(avatar_c, kNodeAvatar * 0.5, kNodeAvatar * 0.5);
    painter->setPen(QColor(255, 255, 255));
    painter->setFont(kind_font_);
    painter->drawText(
        QRectF(avatar_c.x() - kNodeAvatar * 0.5, avatar_c.y() - kNodeAvatar * 0.5,
               kNodeAvatar, kNodeAvatar),
        Qt::AlignCenter, nodeInitial());

    painter->setPen(dark ? theme::Shell().text : QColor(0x1e, 0x29, 0x3b));
    painter->setFont(title_font_);
    painter->drawText(title_rect_, Qt::AlignVCenter | Qt::AlignLeft, title_text_);
    if (!detail_text_.isEmpty()) {
      painter->setPen(dark ? theme::Shell().secondary_text
                           : QColor(0x64, 0x74, 0x8b));
      painter->setFont(detail_font_);
      painter->drawText(detail_rect_, Qt::AlignVCenter | Qt::AlignLeft, detail_text_);
    }
  }

  void paintServiceCard(QPainter* painter, const QColor& accent, bool selected,
                        bool hovered, bool emphasized) {
    const QPainterPath card = RoundedCardPath(shape_rect_, kNodeRadius);
    DrawCardShadow(painter, card);

    // Light rose card — same language as node / channel.
    const bool hot = hovered || selected || emphasized;
    QLinearGradient surface(shape_rect_.topLeft(), shape_rect_.bottomLeft());
    const bool dark = theme::ShellIsDark();
    if (hot) {
      surface.setColorAt(0.0, dark ? QColor(0x4a, 0x2c, 0x30)
                                   : QColor(0xff, 0xe4, 0xe6));
      surface.setColorAt(1.0, dark ? QColor(0x3a, 0x22, 0x26)
                                   : QColor(0xfe, 0xcd, 0xd3));
    } else {
      surface.setColorAt(0.0, dark ? theme::Shell().panel_surface
                                   : QColor(0xff, 0xf1, 0xf2));
      surface.setColorAt(1.0, dark ? theme::Shell().panel_bg
                                   : QColor(0xff, 0xe4, 0xe6));
    }
    const QColor border =
        selected || emphasized
            ? accent
            : (dark ? theme::Shell().border : QColor(0xfe, 0xa3, 0xb4));
    painter->setPen(QPen(border, selected || emphasized ? 1.8 : 1.3));
    painter->setBrush(surface);
    painter->drawPath(card);

    const QPointF avatar_c(shape_rect_.left() + 10.0 + kNodeAvatar * 0.5,
                           shape_rect_.center().y());
    painter->setPen(Qt::NoPen);
    painter->setBrush(accent);
    painter->drawEllipse(avatar_c, kNodeAvatar * 0.5, kNodeAvatar * 0.5);
    painter->setPen(QColor(255, 255, 255));
    painter->setFont(kind_font_);
    painter->drawText(
        QRectF(avatar_c.x() - kNodeAvatar * 0.5, avatar_c.y() - kNodeAvatar * 0.5,
               kNodeAvatar, kNodeAvatar),
        Qt::AlignCenter, QStringLiteral("S"));

    painter->setPen(dark ? theme::Shell().text : QColor(0x1e, 0x29, 0x3b));
    painter->setFont(title_font_);
    painter->drawText(title_rect_, Qt::AlignVCenter | Qt::AlignLeft, title_text_);
    if (!detail_text_.isEmpty()) {
      painter->setPen(dark ? theme::Shell().secondary_text
                           : QColor(0x64, 0x74, 0x8b));
      painter->setFont(detail_font_);
      painter->drawText(detail_rect_, Qt::AlignVCenter | Qt::AlignLeft, detail_text_);
    }
  }

  void paintChannelCapsule(QPainter* painter, const QColor& accent, bool selected,
                           bool hovered, bool emphasized) {
    const QPainterPath capsule = CapsulePath(shape_rect_);
    DrawCardShadow(painter, capsule);

    const ActivityBand band = activityBand();
    const QColor activity = ColorForActivityBand(band);
    const bool hot = hovered || selected || emphasized;
    const bool dark = theme::ShellIsDark();
    QLinearGradient surface(shape_rect_.topLeft(), shape_rect_.bottomLeft());
    if (band == ActivityBand::kHealthy && !hot) {
      surface.setColorAt(0.0, dark ? QColor(0x12, 0x2b, 0x22)
                                   : QColor(0xec, 0xfd, 0xf5));
      surface.setColorAt(1.0, dark ? QColor(0x0e, 0x22, 0x1b)
                                   : QColor(0xd1, 0xfa, 0xe5));
    } else if (band == ActivityBand::kLow && !hot) {
      surface.setColorAt(0.0, dark ? QColor(0x30, 0x27, 0x12)
                                   : QColor(0xff, 0xfb, 0xeb));
      surface.setColorAt(1.0, dark ? QColor(0x26, 0x1f, 0x0e)
                                   : QColor(0xfe, 0xf3, 0xc7));
    } else if (band == ActivityBand::kSilent && !hot) {
      surface.setColorAt(0.0, dark ? theme::Shell().panel_surface
                                   : QColor(0xf8, 0xfa, 0xfc));
      surface.setColorAt(1.0, dark ? theme::Shell().panel_bg
                                   : QColor(0xf1, 0xf5, 0xf9));
    } else if (hot) {
      surface.setColorAt(0.0, dark ? QColor(0x33, 0x28, 0x45)
                                   : QColor(0xf3, 0xe8, 0xff));
      surface.setColorAt(1.0, dark ? QColor(0x2a, 0x20, 0x3a)
                                   : QColor(0xe9, 0xd5, 0xff));
    } else {
      surface.setColorAt(0.0, dark ? theme::Shell().panel_surface
                                   : QColor(0xfa, 0xf5, 0xff));
      surface.setColorAt(1.0, dark ? theme::Shell().panel_bg
                                   : QColor(0xf3, 0xe8, 0xff));
    }

    QColor border = accent;
    if (selected || emphasized) {
      border = accent;
    } else if (activity_initialized_) {
      border = activity;
    } else {
      border = QColor(0xd8, 0xb4, 0xfe);  // violet-300
    }
    painter->setPen(QPen(border, selected || emphasized ? 1.8 : 1.3));
    painter->setBrush(surface);
    painter->drawPath(capsule);

    const double cy = shape_rect_.center().y();
    const QColor port = activity_initialized_ ? activity : QColor(0xc4, 0xb5, 0xfd);
    painter->setPen(Qt::NoPen);
    painter->setBrush(port);
    painter->drawEllipse(QPointF(shape_rect_.left() + 9.0, cy), 3.6, 3.6);
    painter->drawEllipse(QPointF(shape_rect_.right() - 9.0, cy), 3.6, 3.6);

    painter->setPen(dark ? theme::Shell().text : QColor(0x1e, 0x29, 0x3b));
    painter->setFont(title_font_);
    painter->drawText(title_rect_, Qt::AlignVCenter | Qt::AlignLeft, title_text_);
    if (!detail_text_.isEmpty()) {
      painter->setPen(activity_initialized_ ? activity
                                            : (dark ? theme::Shell().secondary_text
                                                    : QColor(0x64, 0x74, 0x8b)));
      painter->setFont(detail_font_);
      painter->drawText(detail_rect_, Qt::AlignVCenter | Qt::AlignRight, detail_text_);
    }
  }

  void layoutLabel() {
    const QFontMetricsF title_metrics(title_font_);
    const QFontMetricsF detail_metrics(detail_font_);

    if (kind_ == integration::GraphVertexKind::kChannel) {
      const double title_width =
          title_metrics.horizontalAdvance(full_label_) + kTextPadding * 2.0 + 28.0;
      const double width =
          std::clamp(title_width, kChannelWidthMin, kChannelWidthMax);
      const double height = kChannelHeight;
      // Keep Hz clear of the decorative end-caps (radius ~4 at ±9 from edges).
      constexpr double kPortClearance = 20.0;
      const double detail_width = std::min(width * 0.28, 88.0);
      const double title_width_budget =
          width - kPortClearance * 2.0 - detail_width - 8.0;
      shape_rect_ = QRectF(-width * 0.5, -height * 0.5, width, height);
      title_text_ = title_metrics.elidedText(full_label_, Qt::ElideMiddle,
                                             static_cast<int>(title_width_budget));
      detail_text_ = detail_metrics.elidedText(
          activity_initialized_ ? FormatChannelHz(activity_hz_)
                                : ShortTypeName(full_detail_),
          Qt::ElideRight, static_cast<int>(detail_width));
      title_rect_ = QRectF(shape_rect_.left() + kPortClearance, shape_rect_.top(),
                           title_width_budget, height);
      detail_rect_ =
          QRectF(shape_rect_.right() - kPortClearance - detail_width,
                 shape_rect_.top(), detail_width, height);
      content_rect_ = shape_rect_;
      return;
    }

    if (kind_ == integration::GraphVertexKind::kNode) {
      const QString raw_detail = ShortTypeName(full_detail_);
      const bool has_detail = !raw_detail.isEmpty();
      const double height = has_detail ? kNodeHeight + 10.0 : kNodeHeight;
      constexpr double kLeftPad = 10.0 + kNodeAvatar + 10.0;
      constexpr double kRightPad = 14.0;
      const double text_w = title_metrics.horizontalAdvance(full_label_) +
                            (has_detail ? detail_metrics.horizontalAdvance(raw_detail)
                                        : 0.0);
      const double width = std::clamp(kLeftPad + text_w + kRightPad, kNodeWidthMin,
                                      kNodeWidthMax);
      shape_rect_ = QRectF(-width * 0.5, -height * 0.5, width, height);
      const double inner_w = width - kLeftPad - kRightPad;
      title_text_ = title_metrics.elidedText(full_label_, Qt::ElideMiddle,
                                             static_cast<int>(inner_w));
      detail_text_ =
          has_detail ? detail_metrics.elidedText(raw_detail, Qt::ElideMiddle,
                                                 static_cast<int>(inner_w))
                     : QString();
      if (has_detail) {
        const double block_h =
            title_metrics.height() + 2.0 + detail_metrics.height();
        const double top = shape_rect_.center().y() - block_h * 0.5;
        title_rect_ = QRectF(shape_rect_.left() + kLeftPad, top, inner_w,
                             title_metrics.height() + 1.0);
        detail_rect_ = QRectF(shape_rect_.left() + kLeftPad, title_rect_.bottom(),
                              inner_w, detail_metrics.height() + 1.0);
      } else {
        title_rect_ =
            QRectF(shape_rect_.left() + kLeftPad, shape_rect_.top(), inner_w, height);
        detail_rect_ = QRectF();
      }
      kind_badge_rect_ = QRectF();
      content_rect_ = shape_rect_.adjusted(-3.0, -3.0, 3.0, 5.0);
      return;
    }

    if (kind_ == integration::GraphVertexKind::kService) {
      const QString raw_title = ShortPathTail(full_label_);
      const QString raw_detail = ShortTypeName(full_detail_);
      const bool has_detail = !raw_detail.isEmpty();
      const double height = has_detail ? kServiceHeight + 10.0 : kServiceHeight;
      constexpr double kLeftPad = 10.0 + kNodeAvatar + 10.0;
      constexpr double kRightPad = 14.0;
      const double text_w =
          title_metrics.horizontalAdvance(raw_title) +
          (has_detail ? detail_metrics.horizontalAdvance(raw_detail) : 0.0);
      const double width = std::clamp(kLeftPad + text_w + kRightPad, kServiceWidthMin,
                                      kServiceWidthMax);
      shape_rect_ = QRectF(-width * 0.5, -height * 0.5, width, height);
      const double inner_w = width - kLeftPad - kRightPad;
      title_text_ = title_metrics.elidedText(raw_title, Qt::ElideMiddle,
                                             static_cast<int>(inner_w));
      detail_text_ =
          has_detail ? detail_metrics.elidedText(raw_detail, Qt::ElideMiddle,
                                                 static_cast<int>(inner_w))
                     : QString();
      if (has_detail) {
        const double block_h =
            title_metrics.height() + 2.0 + detail_metrics.height();
        const double top = shape_rect_.center().y() - block_h * 0.5;
        title_rect_ = QRectF(shape_rect_.left() + kLeftPad, top, inner_w,
                             title_metrics.height() + 1.0);
        detail_rect_ = QRectF(shape_rect_.left() + kLeftPad, title_rect_.bottom(),
                              inner_w, detail_metrics.height() + 1.0);
      } else {
        title_rect_ =
            QRectF(shape_rect_.left() + kLeftPad, shape_rect_.top(), inner_w, height);
        detail_rect_ = QRectF();
      }
      kind_badge_rect_ = QRectF();
      content_rect_ = shape_rect_.adjusted(-3.0, -3.0, 3.0, 5.0);
    }
  }

  int edgeBundleIndex(const GraphVertexItem* peer, const GraphEdgeItem* via_edge,
                      int* total) const;

  void updateToolTip() {
    QString tip = full_label_;
    if (!full_detail_.isEmpty()) {
      tip += QStringLiteral("\n") + full_detail_;
    }
    if (kind_ == integration::GraphVertexKind::kChannel && activity_initialized_) {
      tip += QStringLiteral("\n") + FormatChannelHz(activity_hz_);
    }
    tip += QStringLiteral("\n(") + KindBadge(kind_) + QLatin1Char(')');
    setToolTip(QStringLiteral("<span>%1</span>")
                   .arg(tip.toHtmlEscaped().replace(QLatin1Char('\n'),
                                                    QStringLiteral("<br>"))));
  }

  QString id_;
  integration::GraphVertexKind kind_;
  QString full_label_;
  QString full_detail_;
  QString title_text_;
  QString detail_text_;
  QRectF shape_rect_;
  QRectF content_rect_;
  QRectF kind_badge_rect_;
  QRectF title_rect_;
  QRectF detail_rect_;
  QFont kind_font_;
  QFont title_font_;
  QFont detail_font_;
  std::vector<GraphEdgeItem*> edges_;
  std::function<void()> move_notifier_;
  GraphVisualMode visual_mode_ = GraphVisualMode::kNormal;
  double activity_hz_ = 0.0;
  bool activity_initialized_ = false;
};

class GraphEdgeItem : public QGraphicsObject {
 public:
  GraphEdgeItem(GraphVertexItem* from, GraphVertexItem* to,
                integration::GraphEdgeKind kind, QGraphicsItem* parent = nullptr)
      : QGraphicsObject(parent), from_(from), to_(to), kind_(kind) {
    setZValue(-1.0);
    setAcceptHoverEvents(true);
    setFlag(QGraphicsItem::ItemIsSelectable, false);
    if (from_ != nullptr) {
      from_->registerEdge(this);
    }
    if (to_ != nullptr) {
      to_->registerEdge(this);
    }
    updatePath();
    setToolTip(EdgeKindLabel(kind_));
  }

  bool connects(const GraphVertexItem* a, const GraphVertexItem* b) const {
    return (from_ == a && to_ == b) || (from_ == b && to_ == a);
  }

  bool touches(const GraphVertexItem* vertex) const {
    return from_ == vertex || to_ == vertex;
  }

  GraphVertexItem* fromVertex() const { return from_; }
  GraphVertexItem* toVertex() const { return to_; }
  integration::GraphEdgeKind edgeKind() const { return kind_; }

  void setActivityBand(ActivityBand band) {
    if (activity_band_ == band) {
      return;
    }
    activity_band_ = band;
    update();
  }

  void setVisualMode(GraphVisualMode mode) {
    if (visual_mode_ == mode) {
      return;
    }
    visual_mode_ = mode;
    setZValue(mode == GraphVisualMode::kEmphasized ? 1.0 : -1.0);
    update();
  }

  void setShowLabelAlways(bool enabled) {
    if (show_label_always_ == enabled) {
      return;
    }
    show_label_always_ = enabled;
    update();
  }

  void setFlowPhase(double phase) {
    flow_phase_ = phase;
    if (visual_mode_ == GraphVisualMode::kEmphasized && IsAnimatedFlowEdge(kind_)) {
      update();
    }
  }

  QRectF boundingRect() const override {
    return path_.boundingRect().adjusted(-16, -16, 16, 16);
  }

  QPainterPath shape() const override {
    QPainterPath hit;
    if (path_.isEmpty()) {
      return hit;
    }
    QPainterPathStroker stroker;
    stroker.setWidth(8.0);
    return stroker.createStroke(path_);
  }

  void paint(QPainter* painter, const QStyleOptionGraphicsItem* option,
             QWidget* widget) override {
    Q_UNUSED(option);
    Q_UNUSED(widget);
    if (path_.isEmpty()) {
      return;
    }

    painter->setRenderHint(QPainter::Antialiasing, true);
    QColor color = ColorForEdge(kind_);
    if (kind_ == integration::GraphEdgeKind::kPublish ||
        kind_ == integration::GraphEdgeKind::kSubscribe) {
      if (activity_band_ != ActivityBand::kUnknown) {
        const QColor activity = ColorForActivityBand(activity_band_);
        color = QColor((color.red() * 2 + activity.red()) / 3,
                       (color.green() * 2 + activity.green()) / 3,
                       (color.blue() * 2 + activity.blue()) / 3, color.alpha());
      }
    }
    double width = kind_ == integration::GraphEdgeKind::kRelay ? 1.4 : 1.8;
    if (visual_mode_ == GraphVisualMode::kDimmed) {
      color.setAlpha(28);
      width = 1.2;
    } else if (visual_mode_ == GraphVisualMode::kEmphasized) {
      color = color.lighter(125);
      color.setAlpha(255);
      width = IsAnimatedFlowEdge(kind_) ? 3.4 : 2.6;
    }

    QPen pen(color, width, PenStyleForEdge(kind_), Qt::RoundCap, Qt::RoundJoin);
    painter->setPen(pen);
    painter->setBrush(Qt::NoBrush);
    painter->drawPath(path_);

    if (visual_mode_ == GraphVisualMode::kEmphasized && IsAnimatedFlowEdge(kind_)) {
      // Moving dash overlay — direction follows the edge arrow.
      QPen flow_pen(QColor(255, 255, 255, 200), std::max(1.6, width * 0.55),
                    Qt::CustomDashLine, Qt::RoundCap, Qt::RoundJoin);
      flow_pen.setDashPattern({5.0, 12.0});
      flow_pen.setDashOffset(-flow_phase_);
      painter->setPen(flow_pen);
      painter->drawPath(path_);

      // Traveling packets along the cubic (ring for contrast on light canvas).
      const int packet_count = 3;
      for (int i = 0; i < packet_count; ++i) {
        const double t =
            std::fmod(flow_phase_ * 0.035 + static_cast<double>(i) / packet_count,
                      1.0);
        const QPointF packet =
            CubicBezierPoint(start_, c1_, c2_, end_, static_cast<float>(t));
        painter->setPen(QPen(QColor(0x1e, 0x29, 0x3b, 90), 0.8));
        painter->setBrush(QColor(255, 255, 255, 245));
        painter->drawEllipse(packet, 3.4, 3.4);
        painter->setPen(Qt::NoPen);
        painter->setBrush(color.lighter(130));
        painter->drawEllipse(packet, 2.1, 2.1);
      }
    }

    const QPointF tip = end_;
    const QPointF direction = tip - CubicBezierPoint(start_, c1_, c2_, end_, 0.90);
    DrawArrowHead(painter, tip, direction, color);

    const QString label = EdgeKindLabel(kind_);
    const bool show_label =
        !label.isEmpty() && visual_mode_ != GraphVisualMode::kDimmed &&
        (show_label_always_ || visual_mode_ == GraphVisualMode::kEmphasized ||
         hovered_);
    if (!show_label) {
      return;
    }

    const QPointF label_pos = CubicBezierPoint(start_, c1_, c2_, end_, 0.50);
    QFont label_font;
    label_font.setPointSize(visual_mode_ == GraphVisualMode::kEmphasized || hovered_
                                ? 9
                                : 8);
    label_font.setBold(true);
    const QFontMetricsF metrics(label_font);
    const QRectF text_rect =
        metrics.boundingRect(label).adjusted(-4.0, -2.0, 4.0, 2.0);
    const QRectF bg_rect = text_rect.translated(label_pos - text_rect.center());

    painter->setPen(QPen(QColor(0xc7, 0xe0, 0xf0), 1.0));
    painter->setBrush(QColor(255, 255, 255, 240));
    painter->drawRoundedRect(bg_rect, 3.0, 3.0);
    painter->setPen(color.darker(115));
    painter->setFont(label_font);
    painter->drawText(bg_rect, Qt::AlignCenter, label);
  }

  void updatePath() {
    prepareGeometryChange();
    path_ = QPainterPath();
    if (from_ == nullptr || to_ == nullptr) {
      update();
      return;
    }
    start_ = from_->connectionPoint(to_, this);
    end_ = to_->connectionPoint(from_, this);
    const QPointF delta = end_ - start_;
    const double curve = std::clamp(std::abs(delta.x()) * 0.42, 48.0, 200.0);
    const double lane = laneOffset(from_, to_);
    c1_ = start_ + QPointF((delta.x() >= 0.0 ? curve : -curve), lane);
    c2_ = end_ - QPointF((delta.x() >= 0.0 ? curve : -curve), lane);
    path_.moveTo(start_);
    path_.cubicTo(c1_, c2_, end_);
    update();
  }

 protected:
  void hoverEnterEvent(QGraphicsSceneHoverEvent* event) override {
    Q_UNUSED(event);
    hovered_ = true;
    update();
  }

  void hoverLeaveEvent(QGraphicsSceneHoverEvent* event) override {
    Q_UNUSED(event);
    hovered_ = false;
    update();
  }

 private:
  double laneOffset(const GraphVertexItem* from, const GraphVertexItem* to) const {
    int total = 1;
    const int from_index = from->edgeBundleIndex(to, this, &total);
    const int to_index = to->edgeBundleIndex(from, this, &total);
    const int index = std::max(from_index, to_index);
    const int count = std::max(total, 1);
    return (index - (count - 1) * 0.5) * kConnectionSpread;
  }

  GraphVertexItem* from_ = nullptr;
  GraphVertexItem* to_ = nullptr;
  integration::GraphEdgeKind kind_ = integration::GraphEdgeKind::kPublish;
  QPainterPath path_;
  QPointF start_;
  QPointF end_;
  QPointF c1_;
  QPointF c2_;
  GraphVisualMode visual_mode_ = GraphVisualMode::kNormal;
  ActivityBand activity_band_ = ActivityBand::kUnknown;
  double flow_phase_ = 0.0;
  bool show_label_always_ = false;
  bool hovered_ = false;
};

int GraphVertexItem::edgeBundleIndex(const GraphVertexItem* peer,
                                     const GraphEdgeItem* via_edge,
                                     int* total) const {
  std::vector<GraphEdgeItem*> bundle;
  for (GraphEdgeItem* edge : edges_) {
    if (edge->connects(this, peer)) {
      bundle.push_back(edge);
    }
  }
  std::sort(bundle.begin(), bundle.end(),
            [](const GraphEdgeItem* lhs, const GraphEdgeItem* rhs) {
              return lhs < rhs;
            });
  *total = static_cast<int>(bundle.size());
  for (int i = 0; i < static_cast<int>(bundle.size()); ++i) {
    if (bundle[static_cast<std::size_t>(i)] == via_edge) {
      return i;
    }
  }
  return 0;
}

QPointF GraphVertexItem::connectionPoint(const GraphVertexItem* other,
                                         const GraphEdgeItem* via_edge) const {
  const QRectF rect = shape_rect_.translated(pos());
  const QPointF center = rect.center();
  if (other == nullptr) {
    return center;
  }

  int total = 1;
  const int index = edgeBundleIndex(other, via_edge, &total);
  const double spread_offset = (index - (total - 1) * 0.5) * kConnectionSpread;

  const QPointF other_center = other->shape_rect_.translated(other->pos()).center();
  QPointF delta = other_center - center;
  if (std::abs(delta.x()) < 0.001 && std::abs(delta.y()) < 0.001) {
    delta = QPointF(1.0, 0.0);
  }

  if (kind_ == integration::GraphVertexKind::kChannel) {
    const bool to_right = delta.x() >= 0.0;
    return QPointF(to_right ? rect.right() : rect.left(), center.y() + spread_offset);
  }

  // Node / Service cards: attach to the nearer side of the rounded rect.
  const double rx = rect.width() * 0.5;
  const double ry = rect.height() * 0.5;
  if (std::abs(delta.x()) >= std::abs(delta.y()) * 0.55) {
    return QPointF(center.x() + (delta.x() >= 0.0 ? rx : -rx),
                   center.y() + spread_offset);
  }
  return QPointF(center.x() + spread_offset,
                 center.y() + (delta.y() >= 0.0 ? ry : -ry));
}

void GraphVertexItem::setMoveNotifier(const std::function<void()>& notifier) {
  move_notifier_ = notifier;
}

QVariant GraphVertexItem::itemChange(GraphicsItemChange change, const QVariant& value) {
  if (change == ItemPositionHasChanged) {
    for (GraphEdgeItem* edge : edges_) {
      edge->updatePath();
    }
    if (move_notifier_) {
      move_notifier_();
    }
  }
  return QGraphicsObject::itemChange(change, value);
}

}  // namespace

ChannelGraphView::ChannelGraphView(QWidget* parent) : QGraphicsView(parent) {
  scene_ = new QGraphicsScene(this);
  setScene(scene_);
  setRenderHint(QPainter::Antialiasing, true);
  setRenderHint(QPainter::TextAntialiasing, true);
  setDragMode(QGraphicsView::ScrollHandDrag);
  setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
  setResizeAnchor(QGraphicsView::AnchorViewCenter);
  setViewportUpdateMode(QGraphicsView::BoundingRectViewportUpdate);
  setFrameShape(QFrame::NoFrame);
  setBackgroundBrush(theme::ShellIsDark() ? theme::Shell().panel_bg
                                          : QColor(0xe0, 0xf2, 0xfe));
  setStyleSheet(style::sheet(QStringLiteral("channel_graph")));

  flow_timer_ = new QTimer(this);
  flow_timer_->setInterval(33);
  connect(flow_timer_, &QTimer::timeout, this, &ChannelGraphView::onFlowTick);
  activity_timer_ = new QTimer(this);
  activity_timer_->setInterval(500);
  connect(activity_timer_, &QTimer::timeout, this, &ChannelGraphView::onActivityTick);
  activity_timer_->start();
  connect(scene_, &QGraphicsScene::selectionChanged, this,
          &ChannelGraphView::onSelectionChanged);
}

void ChannelGraphView::setGraph(const integration::TopologyGraph& graph,
                                bool preserve_positions) {
  if (preserve_positions &&
      last_topology_hash_ == QString::fromStdString(graph.topology_hash)) {
    return;
  }

  focused_vertex_id_.clear();
  setFlowAnimationActive(false);

  QHash<QString, QPointF> positions =
      preserve_positions ? saved_positions_ : QHash<QString, QPointF>();
  if (!preserve_positions) {
    positions.clear();
  }

  scene_->clear();
  std::unordered_map<std::string, GraphVertexItem*> items;
  items.reserve(graph.vertices.size());

  int channel_index = 0;
  int service_index = 0;
  const int channel_count = static_cast<int>(std::count_if(
      graph.vertices.begin(), graph.vertices.end(), [](const integration::GraphVertex& vertex) {
        return vertex.kind == integration::GraphVertexKind::kChannel;
      }));
  const int service_count = static_cast<int>(std::count_if(
      graph.vertices.begin(), graph.vertices.end(), [](const integration::GraphVertex& vertex) {
        return vertex.kind == integration::GraphVertexKind::kService;
      }));

  for (const integration::GraphVertex& vertex : graph.vertices) {
    auto* item = new GraphVertexItem(
        QString::fromStdString(vertex.id), vertex.kind,
        QString::fromStdString(vertex.label),
        QString::fromStdString(vertex.detail));
    scene_->addItem(item);

    const QString key = QString::fromStdString(vertex.id);
    if (positions.contains(key)) {
      item->setPos(positions.value(key));
    } else {
      int local_channel_index = channel_index;
      int local_service_index = service_index;
      if (vertex.kind == integration::GraphVertexKind::kChannel) {
        ++channel_index;
      } else if (vertex.kind == integration::GraphVertexKind::kService) {
        ++service_index;
      }
      item->setPos(defaultPositionForVertex(vertex, local_channel_index,
                                            local_service_index, channel_count,
                                            service_count));
    }

    item->setMoveNotifier([this]() { onVertexMoved(); });
    items.emplace(vertex.id, item);
  }

  if (!preserve_positions || saved_positions_.isEmpty()) {
    applyAutoLayout(graph);
    for (const integration::GraphVertex& vertex : graph.vertices) {
      if (auto it = items.find(vertex.id); it != items.end()) {
        positions.insert(QString::fromStdString(vertex.id), it->second->pos());
      }
    }
  }

  std::vector<GraphEdgeItem*> edge_items;
  edge_items.reserve(graph.edges.size());
  for (const integration::GraphEdge& edge : graph.edges) {
    auto from_it = items.find(edge.from_id);
    auto to_it = items.find(edge.to_id);
    if (from_it == items.end() || to_it == items.end()) {
      continue;
    }
    auto* edge_item =
        new GraphEdgeItem(from_it->second, to_it->second, edge.kind);
    scene_->addItem(edge_item);
    edge_items.push_back(edge_item);
  }
  for (GraphEdgeItem* edge_item : edge_items) {
    edge_item->updatePath();
    edge_item->setShowLabelAlways(show_edge_labels_);
  }

  if (!graph.vertices.empty()) {
    int writer_count = 0;
    int reader_count = 0;
    std::unordered_map<std::string, int> pub_count;
    std::unordered_map<std::string, int> sub_count;
    for (const integration::GraphEdge& edge : graph.edges) {
      if (edge.kind == integration::GraphEdgeKind::kPublish ||
          edge.kind == integration::GraphEdgeKind::kRelay) {
        pub_count[edge.from_id] += 1;
      }
      if (edge.kind == integration::GraphEdgeKind::kSubscribe) {
        sub_count[edge.to_id] += 1;
      }
      if (edge.kind == integration::GraphEdgeKind::kRelay) {
        sub_count[edge.to_id] += 1;
      }
    }
    for (const integration::GraphVertex& vertex : graph.vertices) {
      if (vertex.kind != integration::GraphVertexKind::kNode) {
        continue;
      }
      const int pubs = pub_count[vertex.id];
      const int subs = sub_count[vertex.id];
      if (pubs > 0 && subs > 0) {
        if (pubs >= subs) {
          ++writer_count;
        } else {
          ++reader_count;
        }
      } else if (pubs > 0) {
        ++writer_count;
      } else if (subs > 0) {
        ++reader_count;
      }
    }
    updateColumnHeaders(writer_count, channel_count, reader_count, service_count);
  }

  saved_positions_ = positions;
  last_topology_hash_ = QString::fromStdString(graph.topology_hash);
  onActivityTick();
  emit graphRendered(static_cast<int>(graph.vertices.size()),
                     static_cast<int>(graph.edges.size()));
}

QHash<QString, QPointF> ChannelGraphView::savedPositions() const {
  return saved_positions_;
}

void ChannelGraphView::resetSavedPositions() {
  saved_positions_.clear();
  last_topology_hash_.clear();
}

void ChannelGraphView::setArrangeModes(VertexArrangeMode channel_mode,
                                       VertexArrangeMode service_mode) {
  channel_arrange_mode_ = channel_mode;
  service_arrange_mode_ = service_mode;
}

void ChannelGraphView::setNeighborhoodMode(bool enabled) {
  if (neighborhood_mode_ == enabled) {
    return;
  }
  neighborhood_mode_ = enabled;
  if (!focused_vertex_id_.isEmpty()) {
    applyFocusHighlight(focused_vertex_id_);
  } else {
    clearFocusHighlight();
  }
}

void ChannelGraphView::setShowEdgeLabels(bool enabled) {
  if (show_edge_labels_ == enabled) {
    return;
  }
  show_edge_labels_ = enabled;
  applyEdgeLabelPolicy();
}

void ChannelGraphView::zoomToFit() {
  const QRectF bounds = scene_->itemsBoundingRect().adjusted(-120, -100, 120, 120);
  if (bounds.isEmpty()) {
    return;
  }
  fitInView(bounds, Qt::KeepAspectRatio);
  zoom_factor_ = transform().m11();
}

void ChannelGraphView::wheelEvent(QWheelEvent* event) {
  const double factor = event->angleDelta().y() > 0 ? 1.12 : 1.0 / 1.12;
  const double next_zoom = std::clamp(zoom_factor_ * factor, kMinZoom, kMaxZoom);
  const double applied = next_zoom / zoom_factor_;
  zoom_factor_ = next_zoom;
  scale(applied, applied);
  event->accept();
}

void ChannelGraphView::showEvent(QShowEvent* event) {
  QGraphicsView::showEvent(event);
  zoomToFit();
}

namespace {

GraphVertexItem* VertexItemFromSceneItem(QGraphicsItem* item) {
  while (item != nullptr) {
    if (auto* vertex = dynamic_cast<GraphVertexItem*>(item)) {
      return vertex;
    }
    item = item->parentItem();
  }
  return nullptr;
}

}  // namespace

void ChannelGraphView::mousePressEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton) {
    QGraphicsItem* item = itemAt(event->pos());
    GraphVertexItem* vertex = VertexItemFromSceneItem(item);
    if (vertex != nullptr) {
      scene_->clearSelection();
      vertex->setSelected(true);
      applyFocusHighlight(vertex->vertexId());
      // ScrollHandDrag steals left-button moves; disable so ItemIsMovable works.
      setDragMode(QGraphicsView::NoDrag);
      QGraphicsView::mousePressEvent(event);
      return;
    }
    if (item == nullptr) {
      scene_->clearSelection();
      clearFocusHighlight();
    }
  }
  setDragMode(QGraphicsView::ScrollHandDrag);
  QGraphicsView::mousePressEvent(event);
}

void ChannelGraphView::mouseReleaseEvent(QMouseEvent* event) {
  QGraphicsView::mouseReleaseEvent(event);
  setDragMode(QGraphicsView::ScrollHandDrag);
}

void ChannelGraphView::mouseDoubleClickEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton) {
    GraphVertexItem* vertex = VertexItemFromSceneItem(itemAt(event->pos()));
    if (vertex != nullptr) {
      scene_->clearSelection();
      vertex->setSelected(true);
      applyFocusHighlight(vertex->vertexId());
      emit vertexDoubleClicked(vertex->vertexId(), vertex->vertexKind(),
                               vertex->fullLabel(), vertex->fullDetail());
      event->accept();
      return;
    }
  }
  QGraphicsView::mouseDoubleClickEvent(event);
}

void ChannelGraphView::contextMenuEvent(QContextMenuEvent* event) {
  GraphVertexItem* vertex = VertexItemFromSceneItem(itemAt(event->pos()));
  if (vertex != nullptr) {
    scene_->clearSelection();
    vertex->setSelected(true);
    applyFocusHighlight(vertex->vertexId());
    emit vertexContextMenuRequested(vertex->vertexId(), vertex->vertexKind(),
                                    vertex->fullLabel(), vertex->fullDetail(),
                                    event->globalPos());
    event->accept();
    return;
  }
  QGraphicsView::contextMenuEvent(event);
}

std::vector<std::pair<QString, QString>> ChannelGraphView::channelVertices()
    const {
  std::vector<std::pair<QString, QString>> out;
  if (scene_ == nullptr) {
    return out;
  }
  for (QGraphicsItem* item : scene_->items()) {
    auto* vertex = dynamic_cast<GraphVertexItem*>(item);
    if (vertex == nullptr ||
        vertex->vertexKind() != integration::GraphVertexKind::kChannel) {
      continue;
    }
    out.emplace_back(vertex->fullLabel(), vertex->fullDetail());
  }
  return out;
}

void ChannelGraphView::onVertexMoved() {
  const QList<QGraphicsItem*> items = scene_->items();
  for (QGraphicsItem* item : items) {
    auto* vertex = dynamic_cast<GraphVertexItem*>(item);
    if (vertex == nullptr) {
      continue;
    }
    saved_positions_.insert(vertex->vertexId(), vertex->pos());
  }
}

void ChannelGraphView::onSelectionChanged() {
  const QList<QGraphicsItem*> selected = scene_->selectedItems();
  for (QGraphicsItem* item : selected) {
    auto* vertex = dynamic_cast<GraphVertexItem*>(item);
    if (vertex != nullptr) {
      applyFocusHighlight(vertex->vertexId());
      emit vertexSelectionChanged(true, vertex->vertexId(), vertex->vertexKind(),
                                  vertex->fullLabel(), vertex->fullDetail());
      return;
    }
  }
  if (selected.isEmpty()) {
    clearFocusHighlight();
    emit vertexSelectionChanged(false, QString(),
                                integration::GraphVertexKind::kNode, QString(),
                                QString());
  }
}

void ChannelGraphView::onFlowTick() {
  flow_phase_ += 1.6;
  if (flow_phase_ > 100000.0) {
    flow_phase_ = 0.0;
  }
  for (QGraphicsItem* item : scene_->items()) {
    if (auto* edge = dynamic_cast<GraphEdgeItem*>(item)) {
      if (edge->isVisible()) {
        edge->setFlowPhase(flow_phase_);
      }
    }
  }
}

void ChannelGraphView::onActivityTick() {
  if (scene_ == nullptr) {
    return;
  }
  for (QGraphicsItem* item : scene_->items()) {
    auto* vertex = dynamic_cast<GraphVertexItem*>(item);
    if (vertex == nullptr ||
        vertex->vertexKind() != integration::GraphVertexKind::kChannel) {
      continue;
    }
    const integration::ChannelStats stats =
        integration::ChannelStatsRegistry::instance().stats(
            vertex->fullLabel().toStdString());
    vertex->setActivityHz(stats.frequency_hz);
  }
  for (QGraphicsItem* item : scene_->items()) {
    auto* edge = dynamic_cast<GraphEdgeItem*>(item);
    if (edge == nullptr) {
      continue;
    }
    GraphVertexItem* channel = nullptr;
    if (edge->fromVertex() != nullptr &&
        edge->fromVertex()->vertexKind() ==
            integration::GraphVertexKind::kChannel) {
      channel = edge->fromVertex();
    } else if (edge->toVertex() != nullptr &&
               edge->toVertex()->vertexKind() ==
                   integration::GraphVertexKind::kChannel) {
      channel = edge->toVertex();
    }
    if (channel == nullptr) {
      edge->setActivityBand(ActivityBand::kUnknown);
      continue;
    }
    edge->setActivityBand(channel->activityBand());
  }
}

void ChannelGraphView::setFlowAnimationActive(bool active) {
  if (flow_timer_ == nullptr) {
    return;
  }
  if (active) {
    if (!flow_timer_->isActive()) {
      flow_phase_ = 0.0;
      flow_timer_->start();
    }
  } else if (flow_timer_->isActive()) {
    flow_timer_->stop();
  }
}

void ChannelGraphView::applyEdgeLabelPolicy() {
  if (scene_ == nullptr) {
    return;
  }
  for (QGraphicsItem* item : scene_->items()) {
    if (auto* edge = dynamic_cast<GraphEdgeItem*>(item)) {
      edge->setShowLabelAlways(show_edge_labels_);
    }
  }
}

void ChannelGraphView::clearFocusHighlight() {
  focused_vertex_id_.clear();
  setFlowAnimationActive(false);
  for (QGraphicsItem* item : scene_->items()) {
    if (auto* vertex = dynamic_cast<GraphVertexItem*>(item)) {
      vertex->setVisible(true);
      vertex->setVisualMode(GraphVisualMode::kNormal);
    } else if (auto* edge = dynamic_cast<GraphEdgeItem*>(item)) {
      edge->setVisible(true);
      edge->setVisualMode(GraphVisualMode::kNormal);
      edge->setFlowPhase(0.0);
    }
  }
}

void ChannelGraphView::applyFocusHighlight(const QString& vertex_id) {
  focused_vertex_id_ = vertex_id;
  GraphVertexItem* focus_vertex = nullptr;
  for (QGraphicsItem* item : scene_->items()) {
    auto* vertex = dynamic_cast<GraphVertexItem*>(item);
    if (vertex != nullptr && vertex->vertexId() == vertex_id) {
      focus_vertex = vertex;
      break;
    }
  }
  if (focus_vertex == nullptr) {
    clearFocusHighlight();
    return;
  }

  QSet<GraphVertexItem*> related_vertices;
  QSet<GraphEdgeItem*> related_edges;
  related_vertices.insert(focus_vertex);
  for (GraphEdgeItem* edge : focus_vertex->connectedEdges()) {
    if (edge == nullptr ||
        !IsFocusRelatedEdge(focus_vertex->vertexKind(), edge->edgeKind())) {
      continue;
    }
    related_edges.insert(edge);
    if (edge->fromVertex() != nullptr) {
      related_vertices.insert(edge->fromVertex());
    }
    if (edge->toVertex() != nullptr) {
      related_vertices.insert(edge->toVertex());
    }
  }

  for (QGraphicsItem* item : scene_->items()) {
    if (auto* vertex = dynamic_cast<GraphVertexItem*>(item)) {
      const bool related = related_vertices.contains(vertex);
      if (neighborhood_mode_) {
        vertex->setVisible(related);
        vertex->setVisualMode(related ? GraphVisualMode::kEmphasized
                                      : GraphVisualMode::kNormal);
      } else {
        vertex->setVisible(true);
        vertex->setVisualMode(related ? GraphVisualMode::kEmphasized
                                      : GraphVisualMode::kDimmed);
      }
    } else if (auto* edge = dynamic_cast<GraphEdgeItem*>(item)) {
      const bool related = related_edges.contains(edge);
      if (neighborhood_mode_) {
        edge->setVisible(related);
        edge->setVisualMode(related ? GraphVisualMode::kEmphasized
                                    : GraphVisualMode::kNormal);
      } else {
        edge->setVisible(true);
        edge->setVisualMode(related ? GraphVisualMode::kEmphasized
                                    : GraphVisualMode::kDimmed);
      }
    }
  }
  setFlowAnimationActive(!related_edges.isEmpty());
}

void ChannelGraphView::updateColumnHeaders(int writer_count, int channel_count,
                                           int reader_count, int service_count) {
  const double channel_header_y = -56.0;
  auto add_header = [&](const QString& text, int count, double x, double y,
                        const QColor& accent) {
    auto* chip = new ColumnHeaderItem(text, count, accent);
    scene_->addItem(chip);
    chip->setPos(x, y);
  };
  add_header(tr("Writers"), writer_count, layout_.writer_column_x,
             channel_header_y, NodeAccentColor());
  add_header(tr("Channels"), channel_count, layout_.channel_column_x,
             channel_header_y, QColor::fromRgba(kChannelAccentRgb));
  add_header(tr("Readers"), reader_count, layout_.reader_column_x,
             channel_header_y, QColor(0x0e, 0xa5, 0xe9));
  if (service_count > 0) {
    add_header(tr("Services"), service_count,
               layout_.service_origin_x +
                   (std::max(1, layout_.service_columns) - 1) *
                       layout_.service_col_gap * 0.5,
               layout_.service_origin_y - 56.0,
               QColor::fromRgba(kServiceAccentRgb));
  }
}

void ChannelGraphView::applyAutoLayout(const integration::TopologyGraph& graph) {
  std::unordered_map<std::string, GraphVertexItem*> items;
  const QList<QGraphicsItem*> scene_items = scene_->items();
  for (QGraphicsItem* item : scene_items) {
    if (auto* vertex = dynamic_cast<GraphVertexItem*>(item)) {
      items.emplace(vertex->vertexId().toStdString(), vertex);
    }
  }

  const int channel_count = static_cast<int>(std::count_if(
      graph.vertices.begin(), graph.vertices.end(), [](const integration::GraphVertex& vertex) {
        return vertex.kind == integration::GraphVertexKind::kChannel;
      }));
  const int node_count = static_cast<int>(std::count_if(
      graph.vertices.begin(), graph.vertices.end(), [](const integration::GraphVertex& vertex) {
        return vertex.kind == integration::GraphVertexKind::kNode;
      }));
  const int service_count = static_cast<int>(std::count_if(
      graph.vertices.begin(), graph.vertices.end(), [](const integration::GraphVertex& vertex) {
        return vertex.kind == integration::GraphVertexKind::kService;
      }));

  double max_channel_half_width = kChannelWidthMin * 0.5;
  for (const integration::GraphVertex& vertex : graph.vertices) {
    if (vertex.kind != integration::GraphVertexKind::kChannel) {
      continue;
    }
    if (auto it = items.find(vertex.id); it != items.end()) {
      max_channel_half_width =
          std::max(max_channel_half_width, it->second->boundingRect().width() * 0.5);
    }
  }

  const double viewport_width =
      viewport() != nullptr
          ? static_cast<double>(viewport()->width()) /
                std::max(0.2, transform().m11())
          : 1400.0;
  layout_ = ComputeAdaptiveLayoutOptions(
      channel_count, node_count, service_count,
      static_cast<int>(graph.edges.size()), max_channel_half_width, viewport_width,
      channel_arrange_mode_, service_arrange_mode_);

  std::unordered_map<std::string, double> channel_y;
  std::unordered_map<std::string, std::vector<double>> node_channel_ys;
  std::unordered_map<std::string, int> node_pub_count;
  std::unordered_map<std::string, int> node_sub_count;

  const double channel_band_mid_y =
      std::max(0, layout_.channel_rows - 1) * layout_.channel_row_gap * 0.5;

  int channel_index = 0;
  for (const integration::GraphVertex& vertex : graph.vertices) {
    if (vertex.kind != integration::GraphVertexKind::kChannel) {
      continue;
    }
    const QPointF pos = ChannelGridPosition(layout_, channel_index);
    channel_y[vertex.id] = pos.y();
    if (auto it = items.find(vertex.id); it != items.end()) {
      it->second->setPos(pos);
    }
    ++channel_index;
  }

  // When channels are hidden, topology emits kRelay node→node edges instead of
  // pub/sub via channel vertices — still classify writers vs readers.
  int relay_index = 0;
  for (const integration::GraphEdge& edge : graph.edges) {
    if (edge.kind == integration::GraphEdgeKind::kPublish) {
      auto channel_it = channel_y.find(edge.to_id);
      if (channel_it == channel_y.end()) {
        continue;
      }
      node_pub_count[edge.from_id] += 1;
      node_channel_ys[edge.from_id].push_back(channel_it->second);
    } else if (edge.kind == integration::GraphEdgeKind::kSubscribe) {
      auto channel_it = channel_y.find(edge.from_id);
      if (channel_it == channel_y.end()) {
        continue;
      }
      node_sub_count[edge.to_id] += 1;
      node_channel_ys[edge.to_id].push_back(channel_it->second);
    } else if (edge.kind == integration::GraphEdgeKind::kRelay) {
      const double synthetic_y =
          channel_band_mid_y +
          (relay_index - 4) * (layout_.node_row_gap * 0.35);
      node_pub_count[edge.from_id] += 1;
      node_sub_count[edge.to_id] += 1;
      node_channel_ys[edge.from_id].push_back(synthetic_y);
      node_channel_ys[edge.to_id].push_back(synthetic_y);
      ++relay_index;
    }
  }

  // Single spine per side so writers/readers form one vertical column.
  // Pub+sub nodes join the side they use more (writers if tied).
  std::vector<NodeLayoutSlot> writer_slots;
  std::vector<NodeLayoutSlot> reader_slots;
  writer_slots.reserve(static_cast<std::size_t>(node_count));
  reader_slots.reserve(static_cast<std::size_t>(node_count));

  for (const integration::GraphVertex& vertex : graph.vertices) {
    if (vertex.kind != integration::GraphVertexKind::kNode) {
      continue;
    }
    NodeLayoutSlot slot;
    slot.id = vertex.id;
    slot.pub_count = node_pub_count[vertex.id];
    slot.sub_count = node_sub_count[vertex.id];
    auto ys_it = node_channel_ys.find(vertex.id);
    if (ys_it != node_channel_ys.end() && !ys_it->second.empty()) {
      slot.preferred_y = MedianOf(ys_it->second);
    } else {
      slot.preferred_y = channel_band_mid_y;
    }

    if (slot.pub_count > 0 && slot.sub_count > 0) {
      if (slot.pub_count >= slot.sub_count) {
        writer_slots.push_back(slot);
      } else {
        reader_slots.push_back(slot);
      }
    } else if (slot.pub_count > 0) {
      writer_slots.push_back(slot);
    } else if (slot.sub_count > 0) {
      reader_slots.push_back(slot);
    }
  }

  // align_to_channels: writers right-align (ports face channels), readers
  // left-align — keeps a straight column edge despite variable node widths.
  auto place_column = [&](std::vector<NodeLayoutSlot>& node_slots, double spine_x,
                          bool align_to_channels_from_left) {
    if (node_slots.empty()) {
      return;
    }
    std::vector<double> preferred;
    preferred.reserve(node_slots.size());
    for (const NodeLayoutSlot& slot : node_slots) {
      preferred.push_back(slot.preferred_y);
    }
    const std::vector<double> packed =
        PackPreferredPositions(std::move(preferred), layout_.node_row_gap);
    const double column_half = kNodeWidthMax * 0.5;
    for (std::size_t i = 0; i < node_slots.size(); ++i) {
      if (auto it = items.find(node_slots[i].id); it != items.end()) {
        const double half_w =
            std::max(1.0, it->second->boundingRect().width() * 0.5);
        const double center_x =
            align_to_channels_from_left
                ? (spine_x + column_half - half_w)   // writers: right edge shared
                : (spine_x - column_half + half_w);  // readers: left edge shared
        it->second->setPos(center_x, packed[i]);
      }
    }
  };

  place_column(writer_slots, layout_.writer_column_x, true);
  place_column(reader_slots, layout_.reader_column_x, false);

  int service_index = 0;
  for (const integration::GraphVertex& vertex : graph.vertices) {
    if (vertex.kind != integration::GraphVertexKind::kService) {
      continue;
    }
    if (auto it = items.find(vertex.id); it != items.end()) {
      it->second->setPos(ServiceGridPosition(layout_, service_index));
    }
    ++service_index;
  }

  int orphan_index = 0;
  const double orphan_x =
      layout_.service_origin_x - kServiceWidthMax * 0.5 - kNodeWidthMax - 72.0;
  for (const integration::GraphVertex& vertex : graph.vertices) {
    if (vertex.kind != integration::GraphVertexKind::kNode) {
      continue;
    }
    if (node_channel_ys.find(vertex.id) != node_channel_ys.end()) {
      continue;
    }
    if (node_pub_count[vertex.id] > 0 || node_sub_count[vertex.id] > 0) {
      continue;
    }
    if (auto it = items.find(vertex.id); it != items.end()) {
      it->second->setPos(
          orphan_x,
          layout_.service_origin_y + orphan_index * layout_.node_row_gap);
      ++orphan_index;
    }
  }

  for (QGraphicsItem* item : scene_->items()) {
    if (auto* edge = dynamic_cast<GraphEdgeItem*>(item)) {
      edge->updatePath();
    }
  }
}

QPointF ChannelGraphView::defaultPositionForVertex(
    const integration::GraphVertex& vertex, int channel_index, int service_index,
    int channel_count, int service_count) const {
  Q_UNUSED(channel_count);
  Q_UNUSED(service_count);
  switch (vertex.kind) {
    case integration::GraphVertexKind::kChannel:
      return ChannelGridPosition(layout_, channel_index);
    case integration::GraphVertexKind::kService:
      return ServiceGridPosition(layout_, service_index);
    case integration::GraphVertexKind::kNode:
    default:
      return QPointF(layout_.writer_column_x,
                     channel_index * layout_.channel_row_gap);
  }
}

}  // namespace channel_graph
}  // namespace autoviz
