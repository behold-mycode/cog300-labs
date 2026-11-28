#include "firmware_fixture.h"
#include <cstdio>
#include <cstdlib>

// Drive actual ping scheduling and servo settling with synthetic echo times.
// No physical servo or acoustic accuracy is modeled.
int main(int argc,char** argv){
  int cm=argc>1?atoi(argv[1]):50;
  setup();serviceOdometry();tape(7);assert(startArenaSearch());
  unsigned start=nowMs,first=0,previous=0,points=0;
  while(search.state==arena::Search::SCAN && nowMs-start<12000){
    ++nowMs;
    if(pingPending && cm>0 && (micros()-pingStartUs)>=unsigned(cm*58)){
      echoWidthUs=cm*58;echoReady=true;
    }
    serviceSensor();
    if(pingPending)assert(activeSensor==FRONT_SENSOR);
    serviceNavigation();
    if(plotCount && plotTime!=previous){
      assert(plotTail[(plotNext+7)%8].angle==-90+3*int(points));
      if(!points)first=plotTime;
      else assert(plotTime-previous>=69 && plotTime-previous<=116);
      ++points;previous=plotTime;
    }
  }
  assert(points==61);
  printf("%d cm: %lu ms from start, %.1f ms per step\n",cm,
         (unsigned long)(previous-start),double(previous-first)/60);
}
