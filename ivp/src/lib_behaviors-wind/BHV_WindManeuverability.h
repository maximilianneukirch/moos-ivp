#ifndef BHV_WIND_MANEUVER_HEADER
#define BHV_WIND_MANEUVER_HEADER

#include <string>
#include "IvPBehavior.h"

class BHV_WindManeuverability : public IvPBehavior {
public:
  BHV_WindManeuverability(IvPDomain);
  ~BHV_WindManeuverability() {}

  bool         setParam(std::string, std::string);
  void         onSetParamComplete();
  void         onCompleteState();
  void         onIdleState();
  void         onHelmStart();
  void         postConfigStatus();
  void         onRunToIdleState();
  void         onIdleToRunState();
  IvPFunction* onRunState();

protected:
  int          observedSide();
  void         updateCommitSide(double curr_time);
  void         clearCommitment();

private:
  // Configuration: where the wind and own heading are read from
  std::string  m_wind_var;
  std::string  m_heading_var;
  double       m_wind_stale_thresh;

  // Configuration: the no-go zone, as a half-width in degrees either
  // side of the direction the wind is coming FROM.
  double       m_nogo_angle;
  double       m_nogo_util;
  double       m_max_util;

  // Configuration: tack hysteresis. Courses on the committed side get a
  // bonus of m_tack_bonus at the zone edge, tapering linearly to zero
  // m_hyst_span degrees further off the wind. The latch may only flip
  // after the helm has wanted the new side for m_tack_hold_time seconds.
  double       m_tack_bonus;
  double       m_hyst_span;
  double       m_tack_hold_time;

  // State: latest wind and heading
  double       m_wind_dir;
  bool         m_wind_valid;
  double       m_current_hdg;
  bool         m_hdg_valid;

  // State: the tack latch. Sides are +1 (course clockwise of the wind
  // direction, i.e. port tack) and -1 (starboard tack); 0 means unset.
  int          m_commit_side;
  int          m_pending_side;
  double       m_pending_utc;
  double       m_last_utc;
  unsigned int m_tack_count;
};

//--------------------------------------------------------
// Dynamic Loading Block
extern "C" {
  IvPBehavior * createBehavior(std::string name, IvPDomain domain)
  {
    return new BHV_WindManeuverability(domain);
  }
}

#endif
