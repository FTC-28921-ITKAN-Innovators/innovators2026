{
  "startPoint": {
    "x": 80.0,
    "y": 132.5,
    "headingDeg": 0.0,
    "locked": false
  },
  "lines": [
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-1",
      "name": "Garden Line (intake)",
      "endPoint": {
        "x": 133.5,
        "y": 132.5
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      },
      "color": "#eab308",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-2",
      "name": "Straight Back To The Rear Spot: shoot the GARDEN",
      "endPoint": {
        "x": 80.0,
        "y": 129.5
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      },
      "color": "#ca8a04",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-3",
      "name": "Over The HIVE's Corner Into The Side Wall FLOWER, facing it (mech down, blocker shut, intake: hold its POLLEN)",
      "endPoint": {
        "x": 130.0,
        "y": 96.5
      },
      "controlPoints": [
        {
          "x": 103.0,
          "y": 124.0
        },
        {
          "x": 101.0,
          "y": 96.5
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      },
      "color": "#22c55e",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-4",
      "name": "Back Off It, Turning, Down Beside The HIVE (about 3 in off it)",
      "endPoint": {
        "x": 107.5,
        "y": 40.0
      },
      "controlPoints": [
        {
          "x": 104.0,
          "y": 96.5
        },
        {
          "x": 107.5,
          "y": 80.0
        }
      ],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0.0,
              "endProgress": 0.026,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 0.0,
                "endDeg": 0.0
              }
            },
            {
              "startProgress": 0.026,
              "endProgress": 0.064,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 0.0,
                "endDeg": 357.2
              }
            },
            {
              "startProgress": 0.064,
              "endProgress": 0.103,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 357.2,
                "endDeg": 348.8
              }
            },
            {
              "startProgress": 0.103,
              "endProgress": 0.414,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 348.8,
                "endDeg": 281.2
              }
            },
            {
              "startProgress": 0.414,
              "endProgress": 0.466,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 281.2,
                "endDeg": 272.8
              }
            },
            {
              "startProgress": 0.466,
              "endProgress": 0.512,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 272.8,
                "endDeg": 270.0
              }
            },
            {
              "startProgress": 0.512,
              "endProgress": 1.0,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 270.0,
                "endDeg": 270.0
              }
            }
          ]
        }
      },
      "color": "#3b82f6",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-5",
      "name": "Round The HIVE's Corner Into The FLOWER Spot: shoot the side wall FLOWER's POLLEN",
      "endPoint": {
        "x": 94.0,
        "y": 20.0
      },
      "controlPoints": [
        {
          "x": 107.5,
          "y": 32.0
        },
        {
          "x": 103.0,
          "y": 25.0
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      },
      "color": "#2563eb",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-6",
      "name": "Straight Into The End Wall FLOWER: intake + shoot",
      "endPoint": {
        "x": 94.0,
        "y": 12.0
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      },
      "color": "#60a5fa",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-7",
      "name": "Out Of The FLOWER Into The LOADING ZONE In One S, half a turn evenly (intake first)",
      "endPoint": {
        "x": 131.5,
        "y": 37.5
      },
      "controlPoints": [
        {
          "x": 94.0,
          "y": 24.0
        },
        {
          "x": 104.0,
          "y": 24.0
        },
        {
          "x": 118.0,
          "y": 26.0
        },
        {
          "x": 131.5,
          "y": 25.5
        }
      ],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0.0,
              "endProgress": 0.056,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 270.0,
                "endDeg": 270.0
              }
            },
            {
              "startProgress": 0.056,
              "endProgress": 0.155,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 270.0,
                "endDeg": 275.6
              }
            },
            {
              "startProgress": 0.155,
              "endProgress": 0.259,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 275.6,
                "endDeg": 292.5
              }
            },
            {
              "startProgress": 0.259,
              "endProgress": 0.755,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 292.5,
                "endDeg": 67.5
              }
            },
            {
              "startProgress": 0.755,
              "endProgress": 0.849,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 67.5,
                "endDeg": 84.4
              }
            },
            {
              "startProgress": 0.849,
              "endProgress": 0.945,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 84.4,
                "endDeg": 90.0
              }
            },
            {
              "startProgress": 0.945,
              "endProgress": 1.0,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 90.0,
                "endDeg": 90.0
              }
            }
          ]
        }
      },
      "color": "#f97316",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-8",
      "name": "Back Out To The FLOWER Spot, Shoot (the partner's)",
      "endPoint": {
        "x": 94.0,
        "y": 17.0
      },
      "controlPoints": [
        {
          "x": 128.5,
          "y": 19.5
        },
        {
          "x": 111.5,
          "y": 18.5
        }
      ],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0.0,
              "endProgress": 1.0,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 90.0,
                "endDeg": 0.0
              }
            }
          ]
        }
      },
      "color": "#dc2626",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-9",
      "name": "Park: Sideways Up Beside The HIVE, facing the wall",
      "endPoint": {
        "x": 109.0,
        "y": 72.0
      },
      "controlPoints": [
        {
          "x": 112.0,
          "y": 33.0
        },
        {
          "x": 109.0,
          "y": 46.0
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 0.0
      },
      "color": "#94a3b8",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-10",
      "name": "Park: U-Turn Over To The Wall, its one quarter turn",
      "endPoint": {
        "x": 129.0,
        "y": 70.0
      },
      "controlPoints": [
        {
          "x": 109.0,
          "y": 86.0
        },
        {
          "x": 129.0,
          "y": 86.0
        }
      ],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0.0,
              "endProgress": 0.05,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 0.0,
                "endDeg": 0.0
              }
            },
            {
              "startProgress": 0.05,
              "endProgress": 0.133,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 0.0,
                "endDeg": 357.2
              }
            },
            {
              "startProgress": 0.133,
              "endProgress": 0.226,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 357.2,
                "endDeg": 348.8
              }
            },
            {
              "startProgress": 0.226,
              "endProgress": 0.804,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 348.8,
                "endDeg": 281.2
              }
            },
            {
              "startProgress": 0.804,
              "endProgress": 0.884,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 281.2,
                "endDeg": 272.8
              }
            },
            {
              "startProgress": 0.884,
              "endProgress": 0.957,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 272.8,
                "endDeg": 270.0
              }
            },
            {
              "startProgress": 0.957,
              "endProgress": 1.0,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 270.0,
                "endDeg": 270.0
              }
            }
          ]
        }
      },
      "color": "#64748b",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-blue_lm2_turret-11",
      "name": "Park Along The Wall",
      "endPoint": {
        "x": 131.5,
        "y": 46.5
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 270.0
      },
      "color": "#475569",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    }
  ],
  "shapes": [],
  "sequence": [
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-1"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-2"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-3"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-4"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-5"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-6"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-7"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-8"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-9"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-10"
    },
    {
      "kind": "path",
      "lineId": "line-blue_lm2_turret-11"
    }
  ],
  "settings": {
    "rWidth": 18,
    "rHeight": 18,
    "fieldMap": "biobuzz.webp",
    "showHeadingArrow": true
  },
  "version": "1.5.0",
  "timestamp": "2026-11-12T12:00:00+00:00"
}
