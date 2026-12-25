// Test boundary: no virtual cockpit and no equipment commands. The actual
// ChecklistController and workbook parser are linked into the harness.
#include "../../OV/checklist/ChecklistConnector.h"

ChecklistConnector::ChecklistConnector() : sts(nullptr), ctrl(nullptr) {}
ChecklistConnector::~ChecklistConnector() = default;
void ChecklistConnector::Connect(Atlantis* vessel, ChecklistController* controller)
{
    sts = vessel;
    ctrl = controller;
}
bool ChecklistConnector::SetFlashing(const char*, bool) { return true; }
namespace fake { std::string checklistTarget; }
bool ChecklistConnector::IsAtTarget(const char* item, int, const char*) { return item && fake::checklistTarget == item; }
bool ChecklistConnector::SetState(const char*, int, bool, bool) { return false; }
bool ChecklistConnector::SetStateText(const char*, const char*) { return false; }
bool ChecklistConnector::PulseState(const char*, int, const char*) { return false; }
void ChecklistConnector::UpdateHold() {}
void ChecklistConnector::LatchHold(const ChecklistItem&) {}
bool ChecklistConnector::IsHoldLatched(const ChecklistItem&) const { return false; }
void ChecklistConnector::UpdateMarker() {}
bool ChecklistConnector::OmsBurnCompleted() const { return false; }

bool ChecklistConnector::MpsDumpCompleted() const { return false; }
bool ChecklistConnector::CanManuallyVerifyMissingDumpData() const { return false; }

void ChecklistConnector::BeginDPSCommandCheck(const char*, bool) {}
