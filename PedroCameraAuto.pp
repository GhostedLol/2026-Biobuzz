{
  "startPoint": { "x": 50, "y": 9, "heading": "linear", "startDeg": -90, "endDeg": -99.02 },
  "lines": [
    {
      "id": "line-2",
      "name": "2 intake",
      "endPoint": { "x": 8, "y": 8, "heading": "linear", "startDeg": 180, "endDeg": 180 },
      "controlPoints": [],
      "color": "#E67E22",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "line-3",
      "name": "3 back up",
      "endPoint": { "x": 14, "y": 8, "heading": "linear", "startDeg": 180, "endDeg": 180 },
      "controlPoints": [],
      "color": "#8E44AD",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "line-4",
      "name": "4 curve",
      "endPoint": { "x": 58, "y": 135, "heading": "linear", "startDeg": 180, "endDeg": 91.82 },
      "controlPoints": [{ "x": 13.32, "y": 79.36 }],
      "color": "#2980B9",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "line-5",
      "name": "5",
      "endPoint": { "x": 8, "y": 115, "heading": "linear", "startDeg": 91.82, "endDeg": 180 },
      "controlPoints": [],
      "color": "#27AE60",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "line-6",
      "name": "6",
      "endPoint": { "x": 9, "y": 115, "heading": "linear", "startDeg": 180, "endDeg": 180 },
      "controlPoints": [],
      "color": "#C0392B",
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    }
  ],
  "shapes": [],
  "sequence": [
    { "kind": "wait", "id": "w1", "name": "Measure tags", "durationMs": 800 },
    { "kind": "wait", "id": "w2", "name": "1 aim and shoot", "durationMs": 5000 },
    { "kind": "wait", "id": "w3", "name": "2 turn", "durationMs": 500 },
    { "kind": "path", "lineId": "line-2" },
    { "kind": "wait", "id": "w4", "name": "Intake dwell", "durationMs": 500 },
    { "kind": "path", "lineId": "line-3" },
    { "kind": "path", "lineId": "line-4" },
    { "kind": "wait", "id": "w5", "name": "4 aim and shoot", "durationMs": 5000 },
    { "kind": "path", "lineId": "line-5" },
    { "kind": "path", "lineId": "line-6" }
  ]
}
