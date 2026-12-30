#include "autoviz/ui/service/remote_parameters_dialog.hpp"

#include <cstdint>
#include <QCheckBox>
#include <QDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "autoviz/bridge/remote_bridge_client.hpp"

namespace autoviz {
namespace {
constexpr int kMaxEditorLength = 256 * 1024;

QString FormatValue(const QJsonValue& value) {
  const auto bytes =
      QJsonDocument(QJsonArray{value}).toJson(QJsonDocument::Compact);
  return QString::fromUtf8(bytes.mid(1, bytes.size() - 2));
}

void SetParameter(QTreeWidgetItem& row, const QJsonObject& parameter) {
  const auto field = parameter.value("value");
  auto type = parameter.value("type").toString();
  if (type == "protobuf") type = parameter.value("schemaName").toString(type);
  if (type.isEmpty()) {
    if (field.isString()) type = "string";
    if (field.isBool()) type = "bool";
    if (field.isDouble()) type = "number";
  }
  row.setText(0, parameter.value("name").toString());
  row.setText(1, type);
  row.setText(2, FormatValue(field));
  row.setData(0, Qt::UserRole, QVariant::fromValue(parameter));
}

class RemoteParametersDialog : public QDialog {
 public:
  RemoteParametersDialog(QWidget* parent, bridge::RemoteBridgeClient* client)
      : QDialog(parent), client_(client) {
    setWindowTitle(tr("Remote parameters"));
    setObjectName(QStringLiteral("RemoteParametersDialog"));
    setAttribute(Qt::WA_DeleteOnClose);
    resize(720, 420);
    auto* body = new QVBoxLayout(this);
    table_ = new QTreeWidget(this);
    table_->setRootIsDecorated(false);
    table_->setAlternatingRowColors(true);
    table_->setHeaderLabels({tr("Parameter"), tr("Type"), tr("Value")});
    table_->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    body->addWidget(table_);

    auto* filter_row = new QHBoxLayout;
    filter_ = new QLineEdit(this);
    filter_->setPlaceholderText(tr("Filter names (comma-separated)"));
    filter_->setClearButtonEnabled(true);
    filter_row->addWidget(filter_, 1);
    body->addLayout(filter_row);

    auto* controls = new QHBoxLayout;
    refresh_ = new QPushButton(tr("Refresh"), this);
    watch_ = new QCheckBox(tr("Watch selected"), this);
    watch_all_ = new QCheckBox(tr("Watch all"), this);
    edit_ = new QLineEdit(this);
    edit_->setMaxLength(kMaxEditorLength);
    edit_->setPlaceholderText(tr("JSON value"));
    apply_ = new QPushButton(tr("Apply"), this);
    remove_ = new QPushButton(tr("Delete…"), this);
    remove_->setAutoDefault(false);
    controls->addWidget(refresh_);
    controls->addWidget(watch_);
    controls->addWidget(watch_all_);
    controls->addWidget(edit_, 1);
    controls->addWidget(apply_);
    controls->addWidget(remove_);
    body->addLayout(controls);

    status_ = new QLabel(this);
    status_->setTextFormat(Qt::PlainText);
    status_->setWordWrap(true);
    body->addWidget(status_);
    connect(refresh_, &QPushButton::clicked, this, [this] { refresh(); });
    connect(apply_, &QPushButton::clicked, this, [this] { apply(); });
    connect(remove_, &QPushButton::clicked, this, [this] { confirmRemoval(); });
    connect(filter_, &QLineEdit::returnPressed, this, [this] { refresh(); });
    connect(watch_, &QCheckBox::toggled, this, [this](bool enabled) {
      if (enabled && watch_all_->isChecked()) {
        const QSignalBlocker guard(watch_all_);
        watch_all_->setChecked(false);
      }
      syncWatch();
      if (enabled && client_ && !client_->canWatchParameters()) {
        status_->setText(tr("Bridge parameter watching is unavailable."));
      }
    });
    connect(watch_all_, &QCheckBox::toggled, this, [this](bool enabled) {
      if (enabled && watch_->isChecked()) {
        const QSignalBlocker guard(watch_);
        watch_->setChecked(false);
      }
      syncWatch();
      if (enabled && client_ && !client_->canWatchParameters()) {
        status_->setText(tr("Bridge parameter watching is unavailable."));
      }
    });
    connect(table_, &QTreeWidget::currentItemChanged, this,
            [this](QTreeWidgetItem* row) {
              edit_->setText(row ? row->text(2) : QString{});
              syncWatch();
              updateControls();
            });
    refresh();
  }

  ~RemoteParametersDialog() override {
    if (client_) client_->setParameterWatch({});
  }

 private:
  void applyParameterUpdate(const QJsonObject& parameter) {
    const auto name = parameter.value("name").toString();
    if (name.isEmpty()) return;
    QTreeWidgetItem* row = nullptr;
    for (int i = 0; i < table_->topLevelItemCount(); ++i) {
      auto* candidate = table_->topLevelItem(i);
      if (candidate->text(0) == name) {
        row = candidate;
        break;
      }
    }
    if (!row) {
      row = new QTreeWidgetItem(table_);
      table_->sortItems(0, Qt::AscendingOrder);
    }
    SetParameter(*row, parameter);
    if (table_->currentItem() == row && !edit_->isModified()) {
      edit_->setText(row->text(2));
    }
    updateControls();
  }

  void syncWatch() {
    if (!client_) return;
    const QPointer<RemoteParametersDialog> self(this);
    auto on_update = [self](const QJsonObject& parameter) {
      if (self) self->applyParameterUpdate(parameter);
    };
    if (watch_all_->isChecked()) {
      client_->setParameterWatchAll(std::move(on_update));
      return;
    }
    const auto* row = table_->currentItem();
    const auto name = watch_->isChecked() && row ? row->text(0) : QString{};
    client_->setParameterWatch(name, std::move(on_update));
  }

  bool hasCurrentParameter() const {
    const auto* row = table_->currentItem();
    return !busy_ && client_ &&
           loaded_session_ == client_->sessionGeneration() && row &&
           !row->data(0, Qt::UserRole)
                .value<QJsonObject>()
                .value("value")
                .isNull();
  }

  void updateControls() {
    refresh_->setEnabled(!busy_ && client_);
    watch_->setEnabled(client_ && table_->currentItem() &&
                       !watch_all_->isChecked());
    watch_all_->setEnabled(client_ != nullptr);
    const bool current = hasCurrentParameter();
    const bool editable =
        current && client_->canWriteParameters() &&
        table_->currentItem()->text(2).size() <= kMaxEditorLength;
    edit_->setEnabled(editable);
    apply_->setEnabled(editable);
    remove_->setEnabled(current && client_->canUnsetParameters());
  }

  void refresh() {
    if (!client_) return;
    busy_ = true;
    updateControls();
    status_->setText(tr("Reading parameters…"));
    QStringList names;
    const auto filter = filter_->text().trimmed();
    if (!filter.isEmpty()) {
      for (const auto& part : filter.split(QLatin1Char(','), Qt::SkipEmptyParts)) {
        const auto name = part.trimmed();
        if (!name.isEmpty()) names.append(name);
      }
      if (names.size() > 64) {
        busy_ = false;
        status_->setText(tr("Too many parameter names in the filter."));
        updateControls();
        return;
      }
    }
    const QPointer<RemoteParametersDialog> self(this);
    client_->readParameters([self](QJsonObject response, QString error) {
      if (!self) return;
      self->busy_ = false;
      if (!error.isEmpty()) {
        self->status_->setText(error);
        self->updateControls();
        return;
      }
      if (!self->client_) return;
      self->loaded_session_ = self->client_->sessionGeneration();
      const auto* current = self->table_->currentItem();
      const auto selected_name = current ? current->text(0) : QString{};
      auto previous = current
                          ? current->data(0, Qt::UserRole).value<QJsonObject>()
                          : QJsonObject{};
      const bool partial = response.value("partial").toBool();
      QTreeWidgetItem* selected = nullptr;
      {
        const QSignalBlocker guard(self->table_);
        self->table_->clear();
        for (const auto value : response.value("parameters").toArray()) {
          const auto parameter = value.toObject();
          const auto name = parameter.value("name").toString();
          if (name.isEmpty()) continue;
          auto* row = new QTreeWidgetItem(self->table_);
          SetParameter(*row, parameter);
          if (name == selected_name) selected = row;
        }
        if (!selected && !previous.isEmpty() && self->watch_->isChecked()) {
          if (!partial) previous["value"] = QJsonValue::Null;
          selected = new QTreeWidgetItem(self->table_);
          SetParameter(*selected, previous);
        }
        self->table_->setCurrentItem(selected);
      }
      self->table_->sortItems(0, Qt::AscendingOrder);
      if (!selected || !self->edit_->isModified()) {
        self->edit_->setText(selected ? selected->text(2) : QString{});
      }
      self->syncWatch();
      self->status_->setText(
          partial ? self->tr("Some parameters could not be read.")
                  : self->tr("%1 parameters")
                        .arg(self->table_->topLevelItemCount()));
      self->updateControls();
    }, names);
  }

  void apply() {
    if (!hasCurrentParameter() || !client_->canWriteParameters()) {
      updateControls();
      return;
    }
    const auto input =
        QJsonDocument::fromJson("[" + edit_->text().toUtf8() + "]").array();
    if (input.size() != 1 || input.at(0).isNull()) {
      status_->setText(tr("Enter one JSON value to update the parameter."));
      return;
    }
    auto parameter =
        table_->currentItem()->data(0, Qt::UserRole).value<QJsonObject>();
    parameter["value"] = input.at(0);
    const auto name = parameter.value("name").toString();
    busy_ = true;
    updateControls();
    const QPointer<RemoteParametersDialog> self(this);
    client_->writeParameter(
        parameter, [self, name](QJsonObject response, QString error) {
          if (self)
            self->completeMutation(name, response, error,
                                   self->tr("Bridge rejected the update."));
        });
  }

  void confirmRemoval() {
    if (!hasCurrentParameter() || !client_->canUnsetParameters()) {
      updateControls();
      return;
    }
    const auto name = table_->currentItem()->text(0);
    const auto session = loaded_session_;
    auto* confirm =
        new QMessageBox(QMessageBox::Warning, tr("Delete parameter"),
                        tr("Delete the remote parameter “%1”?").arg(name),
                        QMessageBox::Yes | QMessageBox::Cancel, this);
    confirm->setTextFormat(Qt::PlainText);
    confirm->setDefaultButton(QMessageBox::Cancel);
    confirm->setAttribute(Qt::WA_DeleteOnClose);
    connect(confirm, &QMessageBox::finished, this,
            [this, name, session](int result) {
              if (result != QMessageBox::Yes) return;
              if (!hasCurrentParameter() || loaded_session_ != session ||
                  !client_->canUnsetParameters() ||
                  table_->currentItem()->text(0) != name) {
                status_->setText(tr("Refresh parameters before deleting."));
                updateControls();
                return;
              }
              busy_ = true;
              updateControls();
              status_->setText(tr("Deleting parameter…"));
              const QPointer<RemoteParametersDialog> self(this);
              client_->unsetParameter(
                  name, [self, name](QJsonObject response, QString error) {
                    if (self)
                      self->completeMutation(
                          name, response, error,
                          self->tr("Bridge rejected the deletion."));
                  });
            });
    confirm->open();
  }

  void completeMutation(const QString& name, const QJsonObject& response,
                        const QString& error, const QString& rejected) {
    const auto results = response.value("results").toArray();
    const auto result =
        results.isEmpty() ? QJsonObject{} : results.at(0).toObject();
    busy_ = false;
    if (!error.isEmpty() || result.value("name").toString() != name ||
        !result.value("ok").toBool()) {
      status_->setText(error.isEmpty() ? rejected : error);
      updateControls();
      return;
    }
    if (table_->currentItem() && table_->currentItem()->text(0) == name) {
      edit_->setModified(false);
    }
    refresh();
  }

  QPointer<bridge::RemoteBridgeClient> client_;
  QTreeWidget* table_ = nullptr;
  QCheckBox* watch_ = nullptr;
  QCheckBox* watch_all_ = nullptr;
  QLineEdit* filter_ = nullptr;
  QLineEdit* edit_ = nullptr;
  QPushButton* refresh_ = nullptr;
  QPushButton* apply_ = nullptr;
  QPushButton* remove_ = nullptr;
  QLabel* status_ = nullptr;
  uint64_t loaded_session_ = 0;
  bool busy_ = false;
};

}  // namespace

void ShowRemoteParameters(QWidget* parent, bridge::RemoteBridgeClient* client) {
  if (auto* dialog = parent->findChild<QDialog*>(
          QStringLiteral("RemoteParametersDialog"))) {
    dialog->raise();
    dialog->activateWindow();
    return;
  }
  (new RemoteParametersDialog(parent, client))->show();
}

}  // namespace autoviz
