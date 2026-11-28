#pragma once

#include "DACData.h"

#include <sciplot/sciplot.hpp>

#include <string>

using namespace sciplot;

class GraphPlotter {
private:
  DACData &data;
  int maxOccupancy;
  std::vector<std::string> colors = {
      "#F4A6A6", "#F6B8A8", "#F8C6A0", "#F5D29A", "#F4E3A1", "#DDE6A5",
      "#BFDDAA", "#A9D9B5", "#A8DCCB", "#A9DDE0", "#AFCFEA", "#B5C5E8",
      "#C2B9E8", "#D0B8E5", "#E0B9DF", "#EABBD2", "#F0C1C9", "#DFAFAF",
      "#E8C4B0", "#E6D0B0", "#D8D5A9", "#C6D9A9", "#B4D4B5", "#B3D5C9",
      "#B7D6D9", "#B8CFE0", "#C0C9E0", "#CCC2DF", "#D8C3D9", "#E2C7D3",
      "#F2BDB5", "#F2CDAF", "#EED9B4", "#E5E0B5", "#D4E1B7", "#C2E0C1",
      "#B9DFD1", "#B9DFE5", "#BDD7EE", "#C7D0EF", "#D4C9EE", "#E0C8EA",
      "#EAC9E0", "#EFCBD0", "#EAAEBA", "#E9BFA5", "#E8D0A0", "#D7DDA6",
      "#BEDCB0", "#A9D8C0", "#A6D8D8", "#AFCBE5", "#BDBFE3", "#CEB8E0",
      "#DDB9D9", "#E8C0CC", "#F5D6D0", "#F5E0C8", "#E8E6C9", "#D7E8D5"};

public:
  explicit GraphPlotter(DACData &data);

  void plotAirblockDemandHeatmap(int timeSlot);
  void plotSectorDemandHeatmap(int timeSlot, int conf);
  void plotConfiguration(int conf);
  void plotTrajectory(int flowId);
};
