#pragma once
#include <algorithm>
#include <array>
#include <fstream>
#include <iostream>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

class Parameters {
public:
  int start_hour; // starting hour of the time horizon
  int h;          // number of timeslots in one hour
  int t_p;        // minimum number of timeslots for a configuration to be kept
  double epsilon; // tolerance for convergence
  Parameters(int start_hour, int h, int t_p, double epsilon)
      : start_hour(start_hour), h(h), t_p(t_p), epsilon(epsilon) {}
};

class TimeSlot {
public:
  int id;          // indice (0,1,2,...)
  int startMinute; // es. 6
  int endMinute;   // es. 7

  TimeSlot(int id, int startMinute, int endMinute)
      : id(id), startMinute(startMinute), endMinute(endMinute) {}
};

class TimeHorizon {
public:
  std::vector<TimeSlot> slots;

  TimeHorizon(int startHour, int endHour) {
    int id = 0;
    for (int h = startHour; h < endHour; ++h) {
      slots.emplace_back(id++, h, h + 1);
    }
  }

  int size() const { return slots.size(); }

  const TimeSlot &get(int t) const { return slots[t]; }
};

class Flow;

class AirBlock {
public:
  int index;
  int row;
  int col;
  std::vector<int> flows;  // flussi che attraversano l’airblock
  bool hasAirport = false; // indicates if the airblock contains an airport

  std::vector<double> traffic;
  std::vector<int> pLevel;
  std::vector<int> gLevel;

  AirBlock(int index, int r, int c, int ntimes)
      : index(index), row(r), col(c), traffic(ntimes, 0.0), pLevel(ntimes, 0),
        gLevel(ntimes, 0) {}

  double getTraffic(int t);
  // versione con timeslot
  // void setTraffic(TimeSlot& time, double traffic);
  void setTraffic(int time, double traffic);
  int getglevel(int t);
  int getplevel(int t);
  void setglevel(int t, int g);
  void setplevel(int t, int p);
  int getIndex();
  std::vector<int> getFlows();
  int getFlow(int f);
  void addFlow(int flowId);
  bool markAsAirport(bool airport = true);
};

class Sector {
public:
  int index;
  std::vector<AirBlock *> airblocks;

  std::vector<double> capacity;

  Sector(int index, std::vector<AirBlock *> blocks)
      : index(index), airblocks(blocks) {}
  // double getExcess(int t); // ritorna l'eccesso totale del settore
  //  all'intervallo temporale t
  int getIndex();
  void setCapacity(std::vector<double> cap);
  double getCapacity(int t);
  int getNAirblocks();
  double getTraffic(int t);
};

class Configuration {
public:
  int id;

  std::vector<Sector *> sectors;

  Configuration(int id, std::vector<Sector *> s) : id(id), sectors(s) {}
  bool checkSimilarity(Configuration &);

  int getExcess(int t); // ritorna l'eccesso totale della configurazione
  // all'intervallo temporale t
  int getSector(
      int airblock_id); // restituisce l'indice del settore a cui appartiene
};

class Flow {
public:
  int id;
  std::vector<AirBlock *> airblocks;
  std::unordered_map<int, int>
      time_toreach_airblock; // mappa che associa l'indice dell'airblock al
                             // tempo necessario per raggiungerlo
  std::unordered_map<int, int>
      time_through_airblock; // mappa che associa l'indice dell'airblock al
                             // tempo necessario per attraversarlo
  std::vector<int>
      num_of_scheduled_departures; // scheduled_departures[time] indica il
  // numero di partenze programmate per il
  // timeslot time

public:
  Flow(int id, std::vector<AirBlock *> ab,
       std::unordered_map<int, int> time_to_reach,
       std::unordered_map<int, int> time_through,
       std::vector<int> scheduled_departures)
      : id(id), airblocks(ab), time_toreach_airblock(time_to_reach),
        time_through_airblock(time_through),
        num_of_scheduled_departures(scheduled_departures) {}
  Flow(int id, AirBlock *ab, int time_to_reach, int time_through) : id(id) {
    airblocks.push_back(ab),
        time_toreach_airblock[ab->getIndex()] = time_to_reach,
        time_through_airblock[ab->getIndex()] = time_through;
  }

  int getId();
  std::vector<AirBlock *> getAirBlocks();
  static std::vector<Flow *> getFlowsThroughAirBlock(std::vector<Flow *> flows,
                                                     AirBlock *ab);
  int getTimeToReachAirBlock(int ab_id);
  int getTimeThroughAirBlock(int ab_id);
  int getScheduledDepartures(int time);
  int getCumulativeScheduledDepartures(int time);
  int tau_f_a(int t,
              int ab_id); // the earliest entry time in airspace block 'a'
                          // of aircraft in flow 'f' that are still in
                          // airspace block 'a' at time 't'.
  void setScheduledDepartures(std::vector<int> departures);
  int findAbIdxPositionInFlow(
      int ab_idx); // restituisce l'id dell'airblock dato l'indice posizionale
                   // dell'airblock nell'array airblocks del flusso
};

class Grid {
public:
  Grid(int rows, int cols, const TimeHorizon &time);
  // Grid(const std::string& filename);

  int getNRows() const;
  int getNCols() const;

  int index(int row, int col) const;
  std::pair<int, int> coordinates(int id) const;

  AirBlock &airBlock(int row, int col);
  AirBlock &airBlock(int id);

  int getNTimeslots();

  const std::array<double, 3> w = {
      0.10, 0.50, 0.20}; // peso di riduzione della capacit`a per un airblock
                         // colpito con gk,t = g   (parametro)
  const std::array<double, 3> pi = {
      0.0, 0.25,
      0.25}; // quota massima di airblock con pk,t = p in cui il modello di
             // incertezza ammette il verificarsi del maltempo (parametro).

private:
  int m_rows;
  int m_cols;

  std::vector<AirBlock> m_airBlocks;
  TimeHorizon m_time;

  /* Moved to parameters
  int t_p; // minimo slot temporale che deve passare tra due configurazioni
           // diverse */
};

class AuxData {
public:
  std::vector<std::vector<std::vector<int>>> tau_f_a; // for slave, 6.44
  std::vector<int> BigM;                              // for slave, 6.46
  std::vector<std::vector<int>>
      q_t_a; // traffic demand of airblock 'a' at time 't'
  std::vector<std::vector<int>>
      Q_t_s; // traffic demand of sector 's' at time 't'
  std::vector<std::vector<int>>
      e_t_s; // traffic excess of sector 's' at time 't'
  std::vector<std::vector<int>>
      E_t_c;        // traffic excess of configuration 'c' at time 't'
  int totalFlights; // total number of flights
};

class TimeWindow {
public:
  bool enabled = false;
  int startSlot = 0;
  int endSlotExclusive = 0;

  static TimeWindow create(int startHour, int timeHorizonHours,
                           int sourceStartHour, int slotsPerHour) {
    TimeWindow window;

    if (startHour < 0 && timeHorizonHours < 0) {
      return window;
    }
    if (startHour < 0 || timeHorizonHours < 0) {
      throw std::invalid_argument(
          "Both startHour and timeHorizonHours must be provided together");
    }
    if (timeHorizonHours <= 0) {
      throw std::invalid_argument("timeHorizonHours must be greater than 0");
    }
    if (slotsPerHour <= 0) {
      throw std::invalid_argument("Invalid slotsPerHour value");
    }
    if (startHour < sourceStartHour) {
      throw std::invalid_argument(
          "startHour cannot be earlier than source CSV start hour");
    }

    window.enabled = true;
    window.startSlot = (startHour - sourceStartHour) * slotsPerHour;
    window.endSlotExclusive =
        window.startSlot + timeHorizonHours * slotsPerHour;
    return window;
  }
};

class DACData {
public:
  DACData(const std::string &filename);
  DACData(const std::string &filename, int startHour, int timeHorizonHours);
  Parameters parameters;
  Grid grid;
  AuxData aux;
  std::vector<Sector> sectors;
  std::vector<Configuration> configurations;
  std::vector<AirBlock> airblocks;
  std::vector<Flow> flows;

  /* Moved to Parameters */
  // int PERIOD_LENGTH = 60; // lunghezza della discretizzazione temporale in
  //                         // minuti (parametro)
  // double epsilon;         // tolleranza per la condizione di arresto

  int getNConfigurations();
  std::vector<int> getSimilarConfigurationsIndex(
      Configuration &c); // restituisce anche l'indice di c
  void readRest(const std::string &filename, int startHour = -1,
                int timeHorizonHours = -1, int slotsPerHour = -1,
                int sourceStartHour = -1);
  Grid readGrid(const std::string &filename, int startHour = -1,
                int timeHorizonHours = -1, int slotsPerHour = -1,
                int sourceStartHour = -1);
  Parameters readParameters(const std::string &filename, int startHour = -1,
                            int timeHorizonHours = -1);
  void calculateAuxData();

private:
  static std::vector<std::string> split(const std::string &s, char sep);

  static std::string trim(std::string s);
};