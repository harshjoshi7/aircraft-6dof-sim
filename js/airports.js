// Runway data from OurAirports (public domain, ourairports.com/data, runways.csv), retrieved
// 2026-12-10. Coordinates are the runway-end (threshold) positions; elevations in feet; displaced
// thresholds in feet. Heading = true heading of the "le" end.
export const AIRPORTS = [
  { icao: "LOWI", name: "Innsbruck, Austria", note: "Inn valley, Alps on both sides",
    le: { id: "08", lat: 47.258801, lon: 11.330922, elev_ft: 1913, hdg: 81, disp_ft: 197 },
    he: { id: "26", lat: 47.261632, lon: 11.357028, elev_ft: 1900, hdg: 261, disp_ft: 0 },
    length_ft: 6562, width_ft: 148 },
  { icao: "KSFO", name: "San Francisco, USA", note: "runway 28L/10R, bay approach",
    le: { id: "10R", lat: 37.626298, lon: -122.393124, elev_ft: 6, hdg: 118, disp_ft: 0 },
    he: { id: "28L", lat: 37.61172, lon: -122.358367, elev_ft: 13, hdg: 298, disp_ft: 300 },
    length_ft: 11381, width_ft: 200 },
  { icao: "LXGB", name: "Gibraltar", note: "runway crosses the main road; the Rock to the south",
    le: { id: "09", lat: 36.150829, lon: -5.359622, elev_ft: 10, hdg: 88, disp_ft: 443 },
    he: { id: "27", lat: 36.151513, lon: -5.340055, elev_ft: 11, hdg: 268, disp_ft: 368 },
    length_ft: 6000, width_ft: 150 },
  { icao: "NZQN", name: "Queenstown, New Zealand", note: "Remarkables range and Lake Wakatipu",
    le: { id: "05", lat: -45.020123, lon: 168.734924, elev_ft: 1160, hdg: 76, disp_ft: 196 },
    he: { id: "23", lat: -45.016441, lon: 168.758362, elev_ft: 1171, hdg: 256, disp_ft: 171 },
    length_ft: 6204, width_ft: 148 },
  { icao: "EGLC", name: "London City, UK", note: "Docklands, short runway",
    le: { id: "09", lat: 51.505576, lon: 0.044333, elev_ft: 16, hdg: 93, disp_ft: 0 },
    he: { id: "27", lat: 51.504894, lon: 0.066026, elev_ft: 19, hdg: 273, disp_ft: 0 },
    length_ft: 4948, width_ft: 98 },
];
