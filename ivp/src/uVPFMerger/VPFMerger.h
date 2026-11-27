#ifndef VPF_MERGER_H
#define VPF_MERGER_H

#include "MOOS/libMOOS/MOOSLib.h"
#include <vector>
#include <string>

class VPFMerger : public CMOOSApp {
public:
    VPFMerger();
    ~VPFMerger() {};

protected:
    bool OnNewMail(MOOSMSG_LIST &NewMail);
    bool Iterate();
    bool OnConnectToServer();
    bool OnStartUp();
    void RegisterVariables();

private:
    std::vector<int> stringToVPF(const std::string& s);
    std::string vpfToString(const std::vector<int>& vpf);

    // Configuration parameters
    std::string m_vpf_real_var;
    std::string m_vpf_sim_var;
    std::string m_vpf_out_var;
    std::string m_merge_mode;   // "binary" or "density"
    std::string m_status_var;   // key=value status line; "" disables
    double      m_real_timeout; // s; a real VPF older than this is ignored. <=0 disables

    // State variables
    std::vector<int> m_latest_real_vpf;
    std::vector<int> m_latest_sim_vpf;

    double m_real_time;      // MOOSTime() of the last real VPF receipt, 0 = never
    double m_last_warn_utc;  // rate-limit for the mismatch warning
};

#endif