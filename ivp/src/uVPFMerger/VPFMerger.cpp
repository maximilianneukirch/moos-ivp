#include "VPFMerger.h"
#include "MBUtils.h"
#include <iostream>

using namespace std;

//---------------------------------------------------------
// Constructor
VPFMerger::VPFMerger() {
    // Default MOOS variables
    m_vpf_real_var = "VPF_REAL";
    m_vpf_sim_var  = "VPF_SIM";
    m_vpf_out_var  = "VPF";
    m_merge_mode   = "binary";
    m_status_var   = "VPF_MERGE_STATUS";
    m_real_timeout = 2.0;

    m_real_time     = 0.0;
    m_last_warn_utc = 0.0;
}

//---------------------------------------------------------
// Procedure: OnStartUp()
bool VPFMerger::OnStartUp() {
    STRING_LIST sParams;
    m_MissionReader.EnableVerbatimQuoting(false);
    
    if(m_MissionReader.GetConfiguration(GetAppName(), sParams)) {
        STRING_LIST::iterator p;
        for(p = sParams.begin(); p != sParams.end(); p++) {
            string line  = *p;
            string param = tolower(biteStringX(line, '='));
            string value = line;

            if(param == "vpf_real_var") {
                m_vpf_real_var = value;
            } else if(param == "vpf_sim_var") {
                m_vpf_sim_var = value;
            } else if(param == "vpf_out_var") {
                m_vpf_out_var = value;
            } else if(param == "merge_mode") {
                m_merge_mode = tolower(value);
            } else if(param == "status_var") {
                m_status_var = value;
            } else if(param == "real_timeout") {
                m_real_timeout = atof(value.c_str());
            }
        }
    }
    
    RegisterVariables();
    return true;
}

//---------------------------------------------------------
// Procedure: OnConnectToServer()
bool VPFMerger::OnConnectToServer() {
    RegisterVariables();
    return true;
}

//---------------------------------------------------------
// Procedure: RegisterVariables()
void VPFMerger::RegisterVariables() {
    m_Comms.Register(m_vpf_real_var, 0);
    m_Comms.Register(m_vpf_sim_var, 0);
}

//---------------------------------------------------------
// Helper: Convert comma-separated string to vector
std::vector<int> VPFMerger::stringToVPF(const std::string& s) {
    vector<string> s_tokens = parseString(s, ',');
    vector<int> vpf;
    for(const string& token : s_tokens) {
        vpf.push_back(atoi(token.c_str()));
    }
    return vpf;
}

//---------------------------------------------------------
// Helper: Convert vector back to comma-separated string
std::string VPFMerger::vpfToString(const std::vector<int>& vpf) {
    string s_vpf = "";
    for(size_t i = 0; i < vpf.size(); i++) {
        s_vpf += to_string(vpf[i]);
        if(i < vpf.size() - 1) {
            s_vpf += ",";
        }
    }
    return s_vpf;
}

//---------------------------------------------------------
// Procedure: OnNewMail()
bool VPFMerger::OnNewMail(MOOSMSG_LIST &NewMail) {
    MOOSMSG_LIST::iterator p;
    for(p = NewMail.begin(); p != NewMail.end(); p++) {
        CMOOSMsg &msg = *p;
        string key = msg.GetKey();

        if(key == m_vpf_real_var && msg.IsString()) {
            m_latest_real_vpf = stringToVPF(msg.GetString());
            // Receipt time, not msg.GetTime(): the real VPF is written by a
            // Python client whose clock we do not control.
            m_real_time = MOOSTime();
        } else if(key == m_vpf_sim_var && msg.IsString()) {
            m_latest_sim_vpf = stringToVPF(msg.GetString());
        }
    }
    return true;
}

//---------------------------------------------------------
// Procedure: Iterate()
bool VPFMerger::Iterate() {

    // The sim VPF is the backbone: pSimVisionServer runs onboard at helm rate
    // and is always present, so without it there is nothing to publish.
    if(m_latest_sim_vpf.empty())
        return true;

    double now = MOOSTime();
    size_t n   = m_latest_sim_vpf.size();

    // Decide whether the real (camera) VPF can be used this tick. Each failure
    // is distinguishable in the status variable, because they need different
    // fixes: absent = bridge not running, stale = BLE link or camera dead,
    // mismatch = the two producers disagree about the bin grid.
    string mode;
    if(m_latest_real_vpf.empty())
        mode = "sim_only_absent";
    else if(m_latest_real_vpf.size() != n)
        mode = "sim_only_mismatch";
    else if((m_real_timeout > 0) && ((now - m_real_time) > m_real_timeout))
        mode = "sim_only_stale";
    else
        mode = "merged";

    if(mode == "sim_only_mismatch" && (now - m_last_warn_utc > 5.0)) {
        cout << "uVPFMerger WARNING: " << m_vpf_real_var << " has "
             << m_latest_real_vpf.size() << " bins but " << m_vpf_sim_var
             << " has " << n << " -- publishing sim only." << endl;
        m_last_warn_utc = now;
    }

    // Always publish. Gating on "something changed" used to mean that a single
    // bad frame (or a camera that stopped posting) left VPF frozen at its last
    // value while the helm kept steering on it; degrading to sim-only is the
    // safe failure, silence is not.
    std::vector<int> out(n, 0);
    for(size_t i = 0; i < n; i++) {
        int sim  = m_latest_sim_vpf[i];
        int real = (mode == "merged") ? m_latest_real_vpf[i] : 0;

        if(m_merge_mode == "density") {
            // Density VPF (entries also > 1): Add both bins
            out[i] = real + sim;
        } else {
            // Binary VPF (original)
            out[i] = (real > 0 || sim > 0) ? 1 : 0;
        }
    }

    m_Comms.Notify(m_vpf_out_var, vpfToString(out));

    if(!m_status_var.empty()) {
        string status = "mode=" + mode
                      + ",bins=" + uintToString((unsigned int)n)
                      + ",real_bins=" + uintToString((unsigned int)m_latest_real_vpf.size())
                      + ",merge_mode=" + m_merge_mode;
        if(m_real_time > 0)
            status += ",real_age=" + doubleToStringX(now - m_real_time, 2);
        m_Comms.Notify(m_status_var, status);
    }

    return true;
}

//------------------------------------------
// uVPFMerger config block
//ProcessConfig = uVPFMerger
//{
//  AppTick   = 4
//  CommsTick = 4
//
//  // The MOOS variables to subscribe to
//  vpf_real_var = VPF_CAMERA   // E.g., The raw python output
//  vpf_sim_var  = VPF_SIM // E.g., The incoming pSimVisionServer feed
//
//  // The final MOOS variable to publish (The helm expects 'VPF*')
//  vpf_out_var  = VPF
//
//  // Set to 'binary' or 'density'. Note BHV_VisFlocking re-binarizes its
//  // input (VisionModel.cpp), so 'density' only affects other consumers.
//  merge_mode   = density
//
//  // Seconds. A real VPF older than this is ignored and the sim VPF is
//  // published alone, so a dead camera link degrades instead of latching
//  // its last blob forever. <= 0 disables the check.
//  real_timeout = 2.0
//
//  // key=value status line: mode, bins, real_bins, real_age. "" disables.
//  status_var   = VPF_MERGE_STATUS
//}