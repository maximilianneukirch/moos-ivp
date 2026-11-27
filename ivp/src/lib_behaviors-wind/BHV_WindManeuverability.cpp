/*****************************************************************/
/*  BHV_WindManeuverability                                      */
/*                                                               */
/*  A sailing no-go-zone veto. This behavior does not propose a   */
/*  course of its own: it assigns a flat low utility to every     */
/*  course inside the no-go zone and a flat high utility to every */
/*  course outside it, with a hard step at the two zone edges.    */
/*                                                               */
/*  Because the utility outside the zone is flat, the behavior    */
/*  supplying the target course (BHV_Waypoint, BHV_VisFlocking)   */
/*  alone decides where inside the sailable arc the helm settles. */
/*  When the target course is unsailable, the composite maximum   */
/*  therefore lands on whichever zone edge is angularly nearest   */
/*  the target - which is what makes the boat beat upwind.        */
/*                                                               */
/*  A latched tack side keeps the helm from thrashing between the */
/*  two edges when the target course sits near dead upwind.       */
/*****************************************************************/

#include <cmath>
#include <vector>
#include "BHV_WindManeuverability.h"
#include "BuildUtils.h"
#include "MBUtils.h"
#include "ZAIC_Vector.h"
#include "AngleUtils.h"

using namespace std;

// A gap longer than this between two run iterations means the behavior
// was idle or the helm stalled; any pending tack dwell is restarted
// rather than being credited with the whole gap.
#define WIND_MAX_RUN_GAP 2.0

//--------------------------------------------------------
// Constructor
BHV_WindManeuverability::BHV_WindManeuverability(IvPDomain domain) :
  IvPBehavior(domain)
{
  this->setParam("descriptor", "wind_maneuver");

  m_domain = subDomain(m_domain, "course");

  m_wind_var          = "NAV_WIND_DIR_TRUE";
  m_heading_var       = "NAV_HEADING";
  m_wind_stale_thresh = 15.0;

  m_nogo_angle  = 45.0;
  m_nogo_util   = 0.0;
  m_max_util    = 100.0;

  m_tack_bonus     = 10.0;
  m_hyst_span      = 90.0;
  m_tack_hold_time = 3.0;

  m_wind_dir    = 0;
  m_wind_valid  = false;
  m_current_hdg = 0;
  m_hdg_valid   = false;

  m_max_polar_speed = 0;
  m_polar_valid = false;
  m_last_polar_plot = "";

  m_nogo_speed_frac = 0.15;
  m_nogo_penalty = -1000.0;
  m_hysteresis_deg = 30.0;
  m_hysteresis_bonus = 10.0;

  addInfoVars("NAV_WIND_DIR_TRUE");
  addInfoVars("NAV_WIND_DIR_APP");
  addInfoVars("NAV_HEADING");
  addInfoVars("POLAR_PLOT");

  clearCommitment();
  m_last_utc   = -1;
  m_tack_count = 0;
}

//--------------------------------------------------------
// Procedure: setParam
bool BHV_WindManeuverability::setParam(string param, string val)
{
  param = tolower(param);

  if(IvPBehavior::setParam(param, val))
    return(true);

  if(param == "wind_var") {
    if(val == "")
      return(false);
    m_wind_var = val;
    return(true);
  }
  else if(param == "heading_var") {
    if(val == "")
      return(false);
    m_heading_var = val;
    return(true);
  }
  else if(param == "wind_stale_thresh") {
    if(!isNumber(val))
      return(false);
    double dval = atof(val.c_str());
    if(dval < 0)
      return(false);
    m_wind_stale_thresh = dval;
    return(true);
  }
  else if(param == "nogo_angle") {
    if(!isNumber(val))
      return(false);
    double dval = atof(val.c_str());
    // Outside this range the utility vector comes out constant, which is
    // not a weak veto but no veto at all - the helm would silently lose
    // the no-go zone. Refuse the config rather than disarm quietly.
    if((dval <= 0) || (dval >= 90))
      return(false);
    m_nogo_angle = dval;
    return(true);
  }
  else if(param == "nogo_util") {
    if(!isNumber(val))
      return(false);
    m_nogo_util = atof(val.c_str());
    return(true);
  }
  else if(param == "max_util") {
    if(!isNumber(val))
      return(false);
    m_max_util = atof(val.c_str());
    return(true);
  }
  else if(param == "tack_bonus") {
    if(!isNumber(val))
      return(false);
    double dval = atof(val.c_str());
    if(dval < 0)
      return(false);
    m_tack_bonus = dval;
    return(true);
  }
  else if(param == "hyst_span") {
    if(!isNumber(val))
      return(false);
    double dval = atof(val.c_str());
    if((dval < 0) || (dval > 180))
      return(false);
    m_hyst_span = dval;
    return(true);
  }
  else if(param == "tack_hold_time") {
    if(!isNumber(val))
      return(false);
    double dval = atof(val.c_str());
    if(dval < 0)
      return(false);
    m_tack_hold_time = dval;
    return(true);
  }

  // Deprecated parameters. The no-go zone used to be an accidental
  // by-product of where a polar plot crossed a speed threshold; it is
  // now set directly with nogo_angle. These are still accepted so that
  // existing .bhv files load, but they no longer do anything.
  else if((param == "polar_plot")      || (param == "nogo_speed_frac") ||
	  (param == "nogo_penalty")    || (param == "hysteresis_deg")  ||
	  (param == "hysteresis_bonus")) {
    postWMessage("Ignoring deprecated parameter '" + param +
		 "'. Use nogo_angle, nogo_util, max_util, tack_bonus, "
		 "hyst_span and tack_hold_time instead.");
    return(true);
  }

  return(false);
}

//--------------------------------------------------------
// Procedure: onSetParamComplete
void BHV_WindManeuverability::onSetParamComplete()
{
  addInfoVars(m_wind_var);
  addInfoVars(m_heading_var);
  addInfoVars("DESIRED_HEADING");

  // The utility span is what the helm weighs against the other behaviors,
  // so it must not be inverted, and the tack bonus has to fit inside it or
  // the non-committed tack would sink into the no-go band.
  if(m_max_util <= m_nogo_util) {
    postWMessage("max_util must exceed nogo_util; reverting to 0/100.");
    m_nogo_util = 0;
    m_max_util  = 100;
  }

  double span = m_max_util - m_nogo_util;
  if(m_tack_bonus > span) {
    postWMessage("tack_bonus exceeds the max_util/nogo_util span; clipping.");
    m_tack_bonus = span;
  }

  // The bonus tapers off over hyst_span degrees, and that taper is a
  // gradient pulling the course back toward the zone edge. If it is
  // steeper than the target behavior's own course gradient it wins, and
  // the boat hugs the edge instead of steering where it was asked to.
  // Four is the ratio that leaves roughly a 2x margin against a
  // BHV_VisFlocking course function at a comparable priority weight.
  if((m_tack_bonus > 0) && (m_hyst_span > 0) &&
     (m_hyst_span < (4.0 * m_tack_bonus)))
    postWMessage("hyst_span is steep relative to tack_bonus (want hyst_span "
		 ">= 4*tack_bonus); the boat may hug the no-go edge.");
}

//--------------------------------------------------------
// Procedure: clearCommitment
//   Purpose: Drop the tack latch, so that the next run iteration adopts
//            whatever side the boat is actually on.
void BHV_WindManeuverability::clearCommitment()
{
  m_commit_side  = 0;
  m_pending_side = 0;
  m_pending_utc  = 0;
}

//--------------------------------------------------------
// Procedure: observedSide
//   Purpose: Which side of the wind axis the helm currently wants to be
//            on, as +1 or -1, or 0 for "no opinion".
//
//            The signal is DESIRED_HEADING - the helm's own output from
//            the previous iteration - rather than NAV_HEADING. During a
//            tack the bow sweeps continuously through the no-go zone and
//            across the wind axis, so NAV_HEADING changes side halfway
//            through the maneuver and would latch at the worst possible
//            moment. DESIRED_HEADING instead jumps straight from one zone
//            edge to the other and stays there, which is exactly the
//            commitment this latch is meant to track. NAV_HEADING is used
//            only to seed the latch before the helm has decided anything.
int BHV_WindManeuverability::observedSide()
{
  bool ok = false;
  double des_hdg = getBufferDoubleVal("DESIRED_HEADING", ok);
  if(ok) {
    double rel = angle180(des_hdg - m_wind_dir);
    if(fabs(rel) >= m_nogo_angle)
      return((rel >= 0) ? 1 : -1);
    // Inside the zone the helm is mid-transition and the side carries no
    // information; leave the latch alone.
    if(m_commit_side != 0)
      return(0);
  }

  if(m_commit_side == 0 && m_hdg_valid) {
    double rel = angle180(m_current_hdg - m_wind_dir);
    if(fabs(rel) >= m_nogo_angle)
      return((rel >= 0) ? 1 : -1);
  }

  return(0);
}

//--------------------------------------------------------
// Procedure: updateCommitSide
//   Purpose: Maintain the latched tack side. The latch follows the helm,
//            but only once the helm has wanted the opposite side of the
//            wind axis continuously for m_tack_hold_time seconds. The
//            dwell is only there to absorb sensor and VPF noise - the
//            real hysteresis is the tack bonus, which keeps the helm from
//            wanting the other side in the first place.
void BHV_WindManeuverability::updateCommitSide(double curr_time)
{
  if(!m_wind_valid)
    return;

  int obs_side = observedSide();
  if(obs_side == 0)
    return;

  if(m_commit_side == 0) {
    m_commit_side  = obs_side;
    m_pending_side = 0;
    return;
  }

  if(obs_side == m_commit_side) {
    m_pending_side = 0;
    return;
  }

  // The helm wants the other side. Start, or continue, the dwell.
  if(m_pending_side != obs_side) {
    m_pending_side = obs_side;
    m_pending_utc  = curr_time;
    return;
  }

  if((curr_time - m_pending_utc) >= m_tack_hold_time) {
    m_commit_side  = obs_side;
    m_pending_side = 0;
    m_tack_count++;
  }
}

//--------------------------------------------------------
// Procedure: onRunState
IvPFunction* BHV_WindManeuverability::onRunState()
{
  bool ok = false;
<<<<<<< Updated upstream
  // True wind first, apparent as the fallback. The boat's sailing logic
  // (no-go refusal, beating) decides on TRUE wind, so the helm's sailability
  // vote must use the same quantity or the two no-go zones disagree exactly
  // when it matters (low speed, mid-tack). m_app_wind_dir keeps its name: it
  // is the wind reference direction this behavior votes with, whatever its
  // provenance. Platforms that never publish NAV_WIND_DIR_TRUE keep the old
  // behavior unchanged.
  double wdir = getBufferDoubleVal("NAV_WIND_DIR_TRUE", ok);
  if(!ok)
    wdir = getBufferDoubleVal("NAV_WIND_DIR_APP", ok);
  m_app_wind_dir = wdir;
  m_wind_valid = ok;
=======
  double wind_dir = getBufferDoubleVal(m_wind_var, ok);
  double wind_age = getBufferTimeVal(m_wind_var);
>>>>>>> Stashed changes

  // Without a trustworthy wind there is no zone to define. Produce no
  // function at all rather than veto courses against a wind that has
  // since shifted - a stale zone can be pointing anywhere.
  if(!ok) {
    m_wind_valid = false;
    clearCommitment();
    postWMessage("No wind direction available on " + m_wind_var);
    return(0);
  }
  if((m_wind_stale_thresh > 0) && (wind_age > m_wind_stale_thresh)) {
    m_wind_valid = false;
    clearCommitment();
    postWMessage(m_wind_var + " is stale (" +
		 doubleToStringX(wind_age,1) + "s old)");
    return(0);
  }
  m_wind_dir   = angle360(wind_dir);
  m_wind_valid = true;

  m_current_hdg = getBufferDoubleVal(m_heading_var, ok);
  m_hdg_valid   = ok;

  double curr_time = getBufferCurrTime();
  if((m_last_utc < 0) || (curr_time < m_last_utc) ||
     ((curr_time - m_last_utc) > WIND_MAX_RUN_GAP))
    m_pending_side = 0;
  m_last_utc = curr_time;

  updateCommitSide(curr_time);

  int crs_ix = m_domain.getIndex("course");
  if(crs_ix < 0) {
    postWMessage("No course variable in the IvP domain.");
    return(0);
  }
  int crs_pts = m_domain.getVarPoints("course");

  bool hyst_on = (m_tack_bonus > 0) && (m_hyst_span > 0) && (m_commit_side != 0);

  // The bonus is carved out of the top rather than added above max_util,
  // so the total span stays at max_util-nogo_util. Problem::addOF
  // renormalizes any function whose range exceeds 100, which would rescale
  // the bonus by an amount that depends on the bonus itself.
  double base_util = m_max_util - m_tack_bonus;

  vector<double> domain_vec(crs_pts, 0.0);
  vector<double> utility_vec(crs_pts, 0.0);

  for(int i=0; i<crs_pts; i++) {
    double candidate_heading = m_domain.getVal(crs_ix, i);
    domain_vec[i] = candidate_heading;

    // Signed offset from the wind. Zero is dead upwind, since the wind
    // variable holds the direction the wind is coming FROM.
    double rel = angle180(candidate_heading - m_wind_dir);
    double mag = fabs(rel);

    if(mag < m_nogo_angle) {
      utility_vec[i] = m_nogo_util;
      continue;
    }

    double utility = base_util;

    // The bonus is confined to a window just outside the zone edge and
    // tapers to nothing across it. Applied to the whole half-plane it
    // would also put a step at the downwind axis, which drags a
    // dead-downwind target up to 20 degrees off course.
    if(hyst_on && (((rel >= 0) ? 1 : -1) == m_commit_side)) {
      double dist_past_edge = mag - m_nogo_angle;
      if(dist_past_edge <= m_hyst_span)
	utility += m_tack_bonus * (1.0 - (dist_past_edge / m_hyst_span));
    }

    utility_vec[i] = utility;
  }

  ZAIC_Vector zaic_vec(m_domain, "course");
  zaic_vec.setDomainVals(domain_vec);
  zaic_vec.setRangeVals(utility_vec);

  if(zaic_vec.stateOK() == false) {
    postWMessage("ZAIC problems: " + zaic_vec.getErrors());
    return(0);
  }

  IvPFunction *ipf = zaic_vec.extractIvPFunction();
  if(!ipf) {
    postWMessage("FAIL: ZAIC_Vector extracted a NULL function: " +
		 zaic_vec.getErrors());
    return(0);
  }

  postMessage("WIND_NOGO_DIR",    m_wind_dir);
  postMessage("WIND_NOGO_LO",     angle360(m_wind_dir - m_nogo_angle));
  postMessage("WIND_NOGO_HI",     angle360(m_wind_dir + m_nogo_angle));
  postMessage("WIND_COMMIT_SIDE", (double)(m_commit_side));
  postMessage("WIND_TACK_COUNT",  (double)(m_tack_count));
  if(m_hdg_valid)
    postMessage("WIND_IN_NOGO",
		(fabs(angle180(m_current_hdg - m_wind_dir)) < m_nogo_angle)
		? 1.0 : 0.0);

  ipf->setPWT(m_priority_wt);
  return(ipf);
}

//---------------------------------------------------------------
// Procedure: onIdleToRunState / onRunToIdleState
//   Purpose: A latch left over from a previous deployment says nothing
//            about the tack the boat is on now - while the behavior was
//            idle the boat may have been driven by hand.
void BHV_WindManeuverability::onIdleToRunState()
{
  clearCommitment();
  m_last_utc = -1;
}

void BHV_WindManeuverability::onRunToIdleState()
{
  clearCommitment();
  m_last_utc = -1;
}

//---------------------------------------------------------------
// Procedure: postConfigStatus
void BHV_WindManeuverability::postConfigStatus()
{
  string str = "type=BHV_WindManeuverability,name=" + m_descriptor;

  str += ",wind_var="   + m_wind_var;
  str += ",heading_var=" + m_heading_var;
  str += ",nogo_angle=" + doubleToStringX(m_nogo_angle,1);
  str += ",nogo_util="  + doubleToStringX(m_nogo_util,1);
  str += ",max_util="   + doubleToStringX(m_max_util,1);
  str += ",tack_bonus=" + doubleToStringX(m_tack_bonus,1);
  str += ",hyst_span="  + doubleToStringX(m_hyst_span,1);
  str += ",tack_hold_time=" + doubleToStringX(m_tack_hold_time,1);

  postRepeatableMessage("BHV_SETTINGS", str);
}

//---------------------------------------------------------------
// Empty placeholder functions

void BHV_WindManeuverability::onCompleteState() {}
void BHV_WindManeuverability::onIdleState() {}
void BHV_WindManeuverability::onHelmStart() {}
