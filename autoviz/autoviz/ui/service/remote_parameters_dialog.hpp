#pragma once

class QWidget;

namespace autoviz::bridge {
class RemoteBridgeClient;
}

namespace autoviz {
void ShowRemoteParameters(QWidget* parent, bridge::RemoteBridgeClient* client);
}
