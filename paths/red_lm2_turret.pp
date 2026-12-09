{
  "startPoint": {
    "x": 61.5,
    "y": 9.0,
    "headingDeg": 180.0,
    "locked": false
  },
  "lines": [
    {
      "kind": "atomic",
      "id": "line-red_lm2_turret-1",
      "name": "Garden Line (intake)",
      "endPoint": {
        "x": 8.0,
        "y": 9.0
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 180.0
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
      "id": "line-red_lm2_turret-2",
      "name": "Straight Back To The Rear Spot: shoot the GARDEN",
      "endPoint": {
        "x": 61.5,
        "y": 12.0
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 180.0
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
      "id": "line-red_lm2_turret-3",
      "name": "Over The HIVE's Corner Into The Side Wall FLOWER, facing it (mech down, blocker shut, intake: hold its POLLEN)",
      "endPoint": {
        "x": 11.5,
        "y": 45.0
      },
      "controlPoints": [
        {
          "x": 38.5,
          "y": 17.5
        },
        {
          "x": 40.5,
          "y": 45.0
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 180.0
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
      "id": "line-red_lm2_turret-4",
      "name": "Back Off It, Turning, Down Beside The HIVE (about 3 in off it)",
      "endPoint": {
        "x": 34.0,
        "y": 101.5
      },
      "controlPoints": [
        {
          "x": 37.5,
          "y": 45.0
        },
        {
          "x": 34.0,
          "y": 61.5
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
                "startDeg": 180.0,
                "endDeg": 180.0
              }
            },
            {
              "startProgress": 0.026,
              "endProgress": 0.064,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 180.0,
                "endDeg": 177.20000000000005
              }
            },
            {
              "startProgress": 0.064,
              "endProgress": 0.103,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 177.20000000000005,
                "endDeg": 168.79999999999995
              }
            },
            {
              "startProgress": 0.103,
              "endProgress": 0.414,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 168.79999999999995,
                "endDeg": 101.19999999999999
              }
            },
            {
              "startProgress": 0.414,
              "endProgress": 0.466,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 101.19999999999999,
                "endDeg": 92.80000000000001
              }
            },
            {
              "startProgress": 0.466,
              "endProgress": 0.512,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 92.80000000000001,
                "endDeg": 90.0
              }
            },
            {
              "startProgress": 0.512,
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
      "color": "#3b82f6",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-red_lm2_turret-5",
      "name": "Round The HIVE's Corner Into The FLOWER Spot: shoot the side wall FLOWER's POLLEN",
      "endPoint": {
        "x": 47.0,
        "y": 121.5
      },
      "controlPoints": [
        {
          "x": 34.0,
          "y": 109.5
        },
        {
          "x": 38.5,
          "y": 116.5
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 90.0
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
      "id": "line-red_lm2_turret-6",
      "name": "Straight Into The End Wall FLOWER: intake + shoot",
      "endPoint": {
        "x": 47.0,
        "y": 129.5
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90.0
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
      "id": "line-red_lm2_turret-7",
      "name": "Out Of The FLOWER Into The LOADING ZONE In One S, half a turn evenly (intake first)",
      "endPoint": {
        "x": 10.0,
        "y": 104.0
      },
      "controlPoints": [
        {
          "x": 47.0,
          "y": 117.5
        },
        {
          "x": 37.5,
          "y": 117.5
        },
        {
          "x": 23.5,
          "y": 115.5
        },
        {
          "x": 10.0,
          "y": 116.0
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
                "startDeg": 90.0,
                "endDeg": 90.0
              }
            },
            {
              "startProgress": 0.056,
              "endProgress": 0.155,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 90.0,
                "endDeg": 95.60000000000002
              }
            },
            {
              "startProgress": 0.155,
              "endProgress": 0.259,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 95.60000000000002,
                "endDeg": 112.5
              }
            },
            {
              "startProgress": 0.259,
              "endProgress": 0.755,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 112.5,
                "endDeg": 247.5
              }
            },
            {
              "startProgress": 0.755,
              "endProgress": 0.849,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 247.5,
                "endDeg": 264.4
              }
            },
            {
              "startProgress": 0.849,
              "endProgress": 0.945,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 264.4,
                "endDeg": 270.0
              }
            },
            {
              "startProgress": 0.945,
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
      "color": "#f97316",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-red_lm2_turret-8",
      "name": "Back Out To The FLOWER Spot, Shoot (the partner's)",
      "endPoint": {
        "x": 47.0,
        "y": 124.5
      },
      "controlPoints": [
        {
          "x": 13.0,
          "y": 122.0
        },
        {
          "x": 30.0,
          "y": 123.0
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
                "startDeg": 270.0,
                "endDeg": 180.0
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
      "id": "line-red_lm2_turret-9",
      "name": "Park: Sideways Up Beside The HIVE, facing the wall",
      "endPoint": {
        "x": 32.5,
        "y": 69.5
      },
      "controlPoints": [
        {
          "x": 29.5,
          "y": 108.5
        },
        {
          "x": 32.5,
          "y": 95.5
        }
      ],
      "heading": {
        "type": "constant",
        "degrees": 180.0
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
      "id": "line-red_lm2_turret-10",
      "name": "Park: U-Turn Over To The Wall, its one quarter turn",
      "endPoint": {
        "x": 12.5,
        "y": 71.5
      },
      "controlPoints": [
        {
          "x": 32.5,
          "y": 55.5
        },
        {
          "x": 12.5,
          "y": 55.5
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
                "startDeg": 180.0,
                "endDeg": 180.0
              }
            },
            {
              "startProgress": 0.05,
              "endProgress": 0.133,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 180.0,
                "endDeg": 177.20000000000005
              }
            },
            {
              "startProgress": 0.133,
              "endProgress": 0.226,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 177.20000000000005,
                "endDeg": 168.79999999999995
              }
            },
            {
              "startProgress": 0.226,
              "endProgress": 0.804,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 168.79999999999995,
                "endDeg": 101.19999999999999
              }
            },
            {
              "startProgress": 0.804,
              "endProgress": 0.884,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 101.19999999999999,
                "endDeg": 92.80000000000001
              }
            },
            {
              "startProgress": 0.884,
              "endProgress": 0.957,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 92.80000000000001,
                "endDeg": 90.0
              }
            },
            {
              "startProgress": 0.957,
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
      "color": "#64748b",
      "locked": false,
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "kind": "atomic",
      "id": "line-red_lm2_turret-11",
      "name": "Park Along The Wall",
      "endPoint": {
        "x": 10.0,
        "y": 95.0
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90.0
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
      "lineId": "line-red_lm2_turret-1"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-2"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-3"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-4"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-5"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-6"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-7"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-8"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-9"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-10"
    },
    {
      "kind": "path",
      "lineId": "line-red_lm2_turret-11"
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
