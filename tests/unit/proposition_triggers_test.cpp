#include "proposition_triggers.hpp"
#include <stdexcept>
using harness::tiny::PropositionTriggers;
void check(bool passed) { if (!passed) throw std::runtime_error("proposition trigger regression"); }
int main() {
  PropositionTriggers gate;
  gate.update("grasp",true,true,0);gate.update("human",true,true,0);
  check(gate.next(0)=="grasp");check(gate.next(0)=="human");check(!gate.next(0));
  gate.update("grasp",false,false,1);gate.update("grasp",true,true,2);check(!gate.next(2));
  gate.update("grasp",true,false,3);gate.update("grasp",true,true,4);check(!gate.next(4));
  gate.update("grasp",true,true,10000000001LL);check(gate.next(10000000001LL)=="grasp");
  gate.reset();gate.update("grasp",true,true,0);check(!gate.next(250000001));
  gate.reset();gate.update("human",true,true,0);gate.update("human",true,false,1);check(!gate.next(1));
  gate.configure(5000000000LL,1000000000LL);
  gate.update("grasp",true,true,0);check(gate.next(0)=="grasp");
  // A short dip and unknown observations cannot rearm a sustained incident.
  gate.update("grasp",true,false,2000000000LL);
  gate.update("grasp",false,false,2500000000LL);
  gate.update("grasp",true,true,6000000000LL);check(!gate.next(6000000000LL));
  gate.update("grasp",true,false,7000000000LL);
  gate.update("grasp",true,false,8000000000LL);
  gate.update("grasp",true,true,8100000000LL);check(gate.next(8100000000LL)=="grasp");
  // Recovery snoozes all propositions; a suppressed crossing never queues
  // a delayed alert when the snooze ends.
  gate.snooze(9000000000LL,5000000000LL);
  gate.update("human",true,true,10000000000LL);check(!gate.next(10000000000LL));
  gate.update("human",true,true,15000000000LL);check(!gate.next(15000000000LL));
  gate.update("human",true,false,16000000000LL);
  gate.update("human",true,false,17000000000LL);
  gate.update("human",true,true,17100000000LL);check(gate.next(17100000000LL)=="human");
}
