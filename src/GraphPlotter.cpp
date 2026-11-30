#include "GraphPlotter.h"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace sciplot;

GraphPlotter::GraphPlotter(DACData &data) : data(data) {
  int maxAbOccupancy = 0;
  for (int t = 0; t < data.grid.getNTimeslots(); t++) {
    for (int ab_id = 0; ab_id < data.grid.getNRows() * data.grid.getNCols();
         ab_id++) {
      int occupancy = data.aux.q_t_a[t][ab_id];
      if (occupancy > maxAbOccupancy) {
        maxAbOccupancy = occupancy;
      }
    }
  }
  maxOccupancy = maxAbOccupancy;
}

void GraphPlotter::plotAirblockDemandHeatmap(int timeSlot) {
  int T = data.grid.getNTimeslots();
  double nx = data.grid.getNCols();
  double ny = data.grid.getNRows();

  if (timeSlot < 0 || timeSlot >= T)
    throw std::out_of_range("Time slot non valido");

  int N = nx * ny;

  if (static_cast<int>(data.aux.q_t_a[timeSlot].size()) < N) {
    throw std::runtime_error("Numero di occupazioni insufficiente");
  }

  std::ofstream file("airspace_heatmap.dat");
  if (!file)
    throw std::runtime_error("Errore apertura file");

  std::vector<double> x, y, occupancy;

  for (int j = 0; j < ny; ++j) {
    for (int i = 0; i < nx; ++i) {
      const int block = j * nx + i;
      const double value = data.aux.q_t_a[timeSlot][block];

      x.push_back(i + 0.5);
      y.push_back(j + 0.5);
      occupancy.push_back(value);
    }
  }

  Plot2D plot;

  plot.xlabel("COLUMN");
  plot.ylabel("ROW");

  plot.gnuplot("set xrange [0:" + std::to_string(nx) +
               "]\n"
               "set xtics 1 nomirror\n"
               "set yrange [" +
               std::to_string(ny) +
               ":0]\n"
               "set ytics 1 nomirror\n"
               "unset mxtics\n"
               "unset mytics\n"
               "set grid xtics ytics front lc rgb '#eaeaea' lw 1\n"
               "set palette defined (0 'white', 1 '#006eff')\n"
               "set cbrange [0:" +
               std::to_string(maxOccupancy) +
               "]\n"
               "set colorbox\n");

  plot.drawWithVecs("image", x, y, occupancy);

  Figure fig = {{plot}};
  Canvas canvas = {{fig}};

  canvas.size(1000, 800);

  std::string filename =
      "airspace_heatmap_" + std::to_string(timeSlot) + ".png";
  canvas.save(filename);
}

void GraphPlotter::plotSectorDemandHeatmap(int timeSlot, int conf) {
  int T = data.grid.getNTimeslots();
  double nx = data.grid.getNCols();
  double ny = data.grid.getNRows();

  if (timeSlot < 0 || timeSlot >= T)
    throw std::out_of_range("Time slot non valido");

  if (conf < 0 || conf >= data.configurations.size())
    throw std::out_of_range("Configurazione non valida");

  int N = nx * ny;

  if (static_cast<int>(data.aux.q_t_a[timeSlot].size()) < N) {
    throw std::runtime_error("Numero di occupazioni insufficiente");
  }

  std::ofstream file("sector_heatmap.dat");
  if (!file)
    throw std::runtime_error("Errore apertura file");

  std::vector<double> x, y, occupancy;

  for (Sector *sector : data.configurations[conf].sectors) {
    int sector_id = sector->getIndex();
    int value = data.aux.Q_t_s[timeSlot][sector_id];
    for (AirBlock *ab : sector->airblocks) {
      int i = ab->col;
      int j = ab->row;

      x.push_back(i + 0.5);
      y.push_back(j + 0.5);
      occupancy.push_back(value);
    }
  }

  Plot2D plot;

  plot.xlabel("COLUMN");
  plot.ylabel("ROW");

  plot.gnuplot("set xrange [0:" + std::to_string(nx) +
               "]\n"
               "set xtics 1 nomirror\n"
               "set yrange [" +
               std::to_string(ny) +
               ":0]\n"
               "set ytics 1 nomirror\n"
               "unset mxtics\n"
               "unset mytics\n"
               "set grid xtics ytics front lc rgb '#eaeaea' lw 1\n"
               "set palette defined (0 'white', 1 '#ffa33a')\n"
               "set cbrange [0:" +
               std::to_string(maxOccupancy) +
               "]\n"
               "set colorbox\n");

  plot.drawWithVecs("image", x, y, occupancy);

  Figure fig = {{plot}};
  Canvas canvas = {{fig}};

  canvas.size(1000, 800);

  std::string filename = "sector_heatmap_" + std::to_string(timeSlot) + "_" +
                         std::to_string(conf) + ".png";
  canvas.save(filename);
}

void GraphPlotter::plotConfiguration(int conf) {
  int nx = data.grid.getNCols();
  int ny = data.grid.getNRows();

  if (conf < 0 || conf >= static_cast<int>(data.configurations.size()))
    throw std::out_of_range("Configurazione non valida");

  const std::vector<Sector *> &sectors = data.configurations[conf].sectors;
  const int blockCount = nx * ny;

  std::vector<int> sectorOfBlock(blockCount, -1);
  std::vector<double> labelX(sectors.size(), 0.0);
  std::vector<double> labelY(sectors.size(), 0.0);
  std::vector<int> labelBlockCount(sectors.size(), 0);

  for (int sectorIndex = 0; sectorIndex < static_cast<int>(sectors.size());
       ++sectorIndex) {
    for (AirBlock *airBlock : sectors[sectorIndex]->airblocks) {
      int row = airBlock->row;
      int col = airBlock->col;

      if (row < 0 || row >= ny || col < 0 || col >= nx)
        continue;

      int block = row * nx + col;
      sectorOfBlock[block] = sectorIndex;

      labelX[sectorIndex] += col + 0.5;
      labelY[sectorIndex] += row + 0.5;
      ++labelBlockCount[sectorIndex];
    }
  }

  std::vector<double> x, y, occupancy;

  for (int row = 0; row < ny; ++row) {
    for (int col = 0; col < nx; ++col) {
      x.push_back(col + 0.5);
      y.push_back(row + 0.5);
      occupancy.push_back(0.0);
    }
  }

  std::string gnuplotOptions =
      "set title 'Configurazione " + std::to_string(conf) +
      "' font 'Helvetica,18'\n"
      "set xrange [0:" +
      std::to_string(nx) +
      "]\n"
      "set yrange [" +
      std::to_string(ny) +
      ":0]\n"
      "set format x ''\n"
      "set format y ''\n"
      "set border 15 linewidth 2\n"
      "set xtics 1 nomirror\n"
      "set ytics 1 nomirror\n"
      "unset mxtics\n"
      "unset mytics\n"
      "set grid xtics ytics front lc rgb '#d0d0d0' lw 1\n"
      "set palette defined (0 'white', 1 'white')\n"
      "set cbrange [0:1]\n"
      "unset colorbox\n"
      "unset key\n";

  int arrowId = 1;

  for (int row = 0; row < ny; ++row) {
    for (int col = 0; col < nx; ++col) {
      int sectorIndex = sectorOfBlock[row * nx + col];

      if (sectorIndex < 0)
        continue;

      if (row == 0 || sectorOfBlock[(row - 1) * nx + col] != sectorIndex) {
        gnuplotOptions += "set arrow " + std::to_string(arrowId++) +
                          " nohead from " + std::to_string(col) + "," +
                          std::to_string(row) + " to " +
                          std::to_string(col + 1) + "," + std::to_string(row) +
                          " front lw 2 lc rgb '#424242'\n";
      }

      if (row == ny - 1 || sectorOfBlock[(row + 1) * nx + col] != sectorIndex) {
        gnuplotOptions +=
            "set arrow " + std::to_string(arrowId++) + " nohead from " +
            std::to_string(col) + "," + std::to_string(row + 1) + " to " +
            std::to_string(col + 1) + "," + std::to_string(row + 1) +
            " front lw 2 lc rgb '#424242'\n";
      }

      if (col == 0 || sectorOfBlock[row * nx + col - 1] != sectorIndex) {
        gnuplotOptions += "set arrow " + std::to_string(arrowId++) +
                          " nohead from " + std::to_string(col) + "," +
                          std::to_string(row) + " to " + std::to_string(col) +
                          "," + std::to_string(row + 1) +
                          " front lw 2 lc rgb '#424242'\n";
      }

      if (col == nx - 1 || sectorOfBlock[row * nx + col + 1] != sectorIndex) {
        gnuplotOptions +=
            "set arrow " + std::to_string(arrowId++) + " nohead from " +
            std::to_string(col + 1) + "," + std::to_string(row) + " to " +
            std::to_string(col + 1) + "," + std::to_string(row + 1) +
            " front lw 2 lc rgb '#424242'\n";
      }
    }
  }

  for (int sectorIndex = 0; sectorIndex < static_cast<int>(sectors.size());
       ++sectorIndex) {
    if (labelBlockCount[sectorIndex] == 0)
      continue;

    int sectorId = sectors[sectorIndex]->getIndex();
    double centerX = labelX[sectorIndex] / labelBlockCount[sectorIndex];
    double centerY = labelY[sectorIndex] / labelBlockCount[sectorIndex];

    /* stampa "Settore x" */
    gnuplotOptions +=
        "set label " + std::to_string(sectorIndex + 1) + " \" Settore " +
        std::to_string(sectorId) + "\" at " + std::to_string(centerX) + "," +
        std::to_string(centerY) +
        " center front font 'Helvetica,17' textcolor rgb 'black'\n";
  }

  Plot2D plot;
  plot.gnuplot(gnuplotOptions);
  plot.drawWithVecs("image", x, y, occupancy);

  Figure fig = {{plot}};
  Canvas canvas = {{fig}};
  canvas.size(1000, 1000);

  canvas.save("configuration_" + std::to_string(conf) + ".png");
}

void GraphPlotter::plotTrajectory(int flowId) {
  if (flowId < 0 || flowId >= static_cast<int>(data.flows.size())) {
    throw std::out_of_range("Flow ID non valido");
  }
  //
  // std::vector<int> airports;
  // for (AirBlock &ab : data.airblocks) {
  //  if (ab.hasAirport) {
  //    airports.push_back(ab.getIndex());
  //  }
  //}
  //
  // std::vector<double> airportsX, airportsY;
  // for (int ab_id : airports) {
  //  const AirBlock &ab = data.airblocks[ab_id];
  //  airportsX.push_back(ab.col + 0.5);
  //  airportsY.push_back(ab.row + 0.5);
  //}

  const Flow &flow = data.flows[flowId];
  /* trva gli id degli airblock della traiettoria */
  std::vector<int> trajectory;
  for (AirBlock *ab : flow.airblocks) {
    int ab_id = ab->getIndex();
    if (ab_id < 0 || ab_id >= static_cast<int>(data.airblocks.size())) {
      throw std::out_of_range("AirBlock ID non valido nella traiettoria");
    }
    trajectory.push_back(ab_id);
  }

  if (trajectory.empty()) {
    throw std::runtime_error("La traiettoria del flusso è vuota");
  }

  int nx = data.grid.getNCols();
  int ny = data.grid.getNRows();

  std::vector<double> x, y;

  for (int ab_id : trajectory) {
    const AirBlock &ab = data.airblocks[ab_id];
    x.push_back(ab.col + 0.5);
    y.push_back(ab.row + 0.5);
  }

  Plot2D plot;

  plot.gnuplot("set title 'Flusso " + std::to_string(flowId) +
               "' font 'Helvetica,18'\n"
               "set xrange [0:" +
               std::to_string(nx) +
               "]\n"
               "set yrange [" +
               std::to_string(ny) +
               ":0]\n"
               "set format x ''\n"
               "set format y ''\n"
               "set border 15 linewidth 2\n"
               "set xtics 1 nomirror\n"
               "set ytics 1 nomirror\n"
               "unset mxtics\n"
               "unset mytics\n"
               "set grid xtics ytics front lc rgb '#d0d0d0' lw 1\n"
               "unset colorbox\n"
               "set key inside top right font 'Helvetica,14'\n");

  for (size_t i = 0; i < x.size(); ++i) {
    plot.gnuplot(
        "set object rect from " + std::to_string(x[i] - 0.5) + "," +
        std::to_string(y[i] - 0.5) + " to " + std::to_string(x[i] + 0.5) + "," +
        std::to_string(y[i] + 0.5) +
        " fc rgb '#74b5ff' fs solid 0.4 border lc rgb '#5ba7ff' behind\n");
  }

  // plot.drawWithVecs("lines", x, y)
  //     .lineColor("#5ba7ff")
  //     .lineWidth(5)
  //     //.pointType(7)
  //     //.pointSize(0.8)
  //     .label("Traiettoria");

  std::vector<double> startX = {x.front()};
  std::vector<double> startY = {y.front()};
  plot.drawWithVecs("points", startX, startY)
      .pointType(5)
      .pointSize(2.4)
      .lineColor("#0088ff")
      .label("Ingresso");

  std::vector<double> endX = {x.back()};
  std::vector<double> endY = {y.back()};
  plot.drawWithVecs("points", endX, endY)
      .pointType(9)
      .pointSize(2.0)
      .lineColor("#0088ff")
      .label("Arrivo");

  // plot.drawWithVecs("points", airportsX, airportsY)
  //     .pointType(3)
  //     .pointSize(1.8)
  //     .lineColor("#ffd000");

  Figure fig = {{plot}};
  Canvas canvas = {{fig}};
  canvas.size(1000, 1000);

  canvas.save("trajectory_flow_" + std::to_string(flowId) + ".png");
}