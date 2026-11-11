# NEMO: a swarm of floating robots

**Aetherius** is the software that drives the NEMO swarm. A webcam watches a pool, a YOLO model finds every robot in the image, and a Python dashboard sends each robot its position and target over Wi-Fi (MQTT). Each robot is an ESP32 with a compass and three thrusters, and it runs its own control loops to reach the target.

This README is written for the next person who takes over the project. Read it from top to bottom once. After that, use it as a reference.

---

## Table of contents

1. [Why this project](#1-why-this-project)
2. [What the system does](#2-what-the-system-does)
3. [Architecture](#3-architecture)
4. [Setup](#4-setup)
5. [Using the dashboard](#5-using-the-dashboard)
6. [How it works](#6-how-it-works)
7. [Motion control](#7-motion-control)
8. [MQTT reference](#8-mqtt-reference)
9. [The simulator](#9-the-simulator)
10. [Training a new vision model](#10-training-a-new-vision-model)
11. [Developer guide](#11-developer-guide)
12. [Troubleshooting](#12-troubleshooting)
13. [Known limitations and next steps](#13-known-limitations-and-next-steps)

---

## 1. Why this project

NEMO studies **swarm robotics on the water surface**. The goal is to coordinate several small, identical robots so that together they can do things a single robot cannot: hold a formation, cover an area, and later explore or map it.

The swarm has **5 robots**: Nemo 1 to Nemo 5. Each one has a different color so the camera can tell them apart. Each robot:

- floats, and is waterproof;
- has a round body with **three arms 120° apart**, each with a thruster, so it is **omnidirectional**: it can move in any direction and turn on the spot (3 degrees of freedom);
- carries an **ESP32** (Wi-Fi), an **LSM303 compass** (heading) and three bidirectional ESCs.

The robots cannot see where they are. The **overhead camera** gives them their position, and the **compass** gives them their heading. The project combines the two: a central computer measures positions, and each robot does its own low-level control.

The mechanical design, the assembly manual and the full report of the previous team are in the previous team's repository (_Nemo project final report_, _Assembly manual_, _Compass calibration_). Read them to understand the hardware.

---

## 2. What the system does

Here is what happens when you click on the video to send Nemo 3 somewhere:

1. The **webcam** films the pool from above (1280×720).
2. **YOLO + ByteTrack** detect and track every robot and give each one its ID (1–5). Positions are expressed in a shared 640×360 frame.
3. The **dashboard** publishes `Nemo3/x_pos`, `Nemo3/y_pos` about 30 times per second, and on your click publishes `Nemo3/desired_x_pos`, `Nemo3/desired_y_pos` and `Nemo3/state = 2` (POSITION).
4. The **robot** receives these through the MQTT broker. Each time a new position arrives, it computes the direction and speed to use. Every 10 ms it holds its heading with the compass, mixes the result into three thruster commands, and sends them to the ESCs.
5. The robot publishes **telemetry** (heading, motor commands, direction of travel) every 50 ms, and the dashboard displays it.

If the robot hears nothing for 1 second (dashboard closed, Wi-Fi lost), it **stops by itself**.

---

## 3. Architecture

Everything goes through one **MQTT broker** (Mosquitto). Nothing talks to anything else directly: the dashboard, the robots and the simulator only publish and subscribe to topics.

````drawio
<mxfile>
  <diagram id="vE6mSk3q7nLcVMIYRTsj" name="Page-1">
    <mxGraphModel dx="1187" dy="1330" grid="1" gridSize="10" guides="1" tooltips="0" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="827" pageHeight="1169" math="0" shadow="0">
      <root>
        <mxCell id="0" />
        <mxCell id="1" parent="0" />
        <UserObject label="" mermaidData="{&#xa;  &quot;data&quot;: &quot;graph TD\n    Camera((Webcam)) -.-&gt;|video| Tracker\n\n    subgraph Dashboard[\&quot;Dashboard (system/main.py)\&quot;]\n        Tracker[\&quot;VisionTracker&lt;br/&gt;YOLO + ByteTrack\&quot;]\n        Orch[\&quot;SwarmOrchestrator\&quot;]\n        UI[\&quot;DashboardUI (Tkinter)\&quot;]\n        State[\&quot;RobotState x5\&quot;]\n        Tracker --&gt;|robot id, x, y| Orch\n        UI &lt;--&gt;|callbacks| Orch\n        Orch &lt;--&gt; State\n    end\n\n    Broker((\&quot;MQTT broker&lt;br/&gt;Mosquitto :1883\&quot;))\n    Orch &lt;--&gt;|\&quot;commands / telemetry\&quot;| Broker\n\n    Broker &lt;--&gt; R1[\&quot;Nemo 1&lt;br/&gt;ESP32 firmware\&quot;]\n    Broker &lt;--&gt; R2[\&quot;Nemo 2 ... Nemo 5\&quot;]\n    Broker &lt;--&gt; Sim[\&quot;simulation.py&lt;br/&gt;(replaces camera + robots)\&quot;]&quot;,&#xa;  &quot;config&quot;: null&#xa;}" id="20">
          <mxCell connectable="0" parent="1" style="group;transparentBounds=1;editIcon=1;lockedGroup=0;groupPadding=10;" vertex="1">
            <mxGeometry as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="Dashboard (system/main.py)" mermaidId="n:Dashboard" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;verticalAlign=top;fillColor=light-dark(#ffffde,#1f2020);strokeColor=light-dark(#aaaa33,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Dashboard (system/main.py)" id="2">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;verticalAlign=top;fillColor=light-dark(#ffffde,#1f2020);strokeColor=light-dark(#aaaa33,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="434" width="525" x="250" y="140" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="VisionTracker&#xa;YOLO + ByteTrack" mermaidId="n:Tracker" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="VisionTracker&#xa;YOLO + ByteTrack" id="3">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="73" width="187" x="35" y="45" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="SwarmOrchestrator" mermaidId="n:Orch" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="SwarmOrchestrator" id="4">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="198" x="156" y="187" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="DashboardUI (Tkinter)" mermaidId="n:UI" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="DashboardUI (Tkinter)" id="5">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="218" x="272" y="55" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="RobotState x5" mermaidId="n:State" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="RobotState x5" id="6">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="160" x="42" y="355" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="x , y coordinates" mermaidId="e:Tracker-&gt;Orch#0" mermaidBaseStyle="curved=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.22;entryY=0;" mermaidBaseValue="robot id, x, y" id="17">
          <mxCell edge="1" parent="2" source="3" style="curved=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.22;entryY=0;" target="4">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="128" y="153" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:UI-&gt;Orch#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.78;entryY=0;" mermaidBaseValue="callbacks" id="18">
          <mxCell edge="1" parent="2" source="5" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.78;entryY=0;" target="4">
            <mxGeometry relative="1" as="geometry">
              <Array as="points" />
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Orch-&gt;State#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.2;exitY=1;entryX=0.5;entryY=0;" mermaidBaseValue="" id="19">
          <mxCell edge="1" parent="2" source="4" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.2;exitY=1;entryX=0.5;entryY=0;" target="6">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="122" y="276" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="Webcam" mermaidId="n:Camera" mermaidBaseStyle="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Webcam" id="7">
          <mxCell parent="20" style="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="90" width="90" x="333.5" y="10" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="MQTT broker&#xa;Mosquitto :1883" mermaidId="n:Broker" mermaidBaseStyle="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="MQTT broker&#xa;Mosquitto :1883" id="8">
          <mxCell parent="20" style="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="144" width="144" x="397" y="650" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="Nemo 1&#xa;ESP32 firmware" mermaidId="n:R1" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Nemo 1&#xa;ESP32 firmware" id="9">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="73" width="172" x="150" y="869" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="Nemo 2 ... Nemo 5" mermaidId="n:R2" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Nemo 2 ... Nemo 5" id="10">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="195" x="372" y="879" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="simulation.py&#xa;(replaces camera + robots)" mermaidId="n:Sim" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="simulation.py&#xa;(replaces camera + robots)" id="11">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="73" width="253" x="617" y="869" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="video" mermaidId="e:Camera-&gt;Tracker#0" mermaidBaseStyle="curved=1;dashed=1;dashPattern=2 3;fixDash=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" mermaidBaseValue="video" id="12">
          <mxCell edge="1" parent="20" source="7" style="curved=1;dashed=1;dashPattern=2 3;fixDash=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" target="3">
            <mxGeometry relative="1" as="geometry">
              <Array as="points" />
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="commands / telemetry" mermaidId="e:Orch-&gt;Broker#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.82;exitY=1;entryX=0;entryY=0.36;" mermaidBaseValue="commands / telemetry" id="13">
          <mxCell edge="1" parent="20" source="4" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.82;exitY=1;entryX=0.5;entryY=0;entryDx=0;entryDy=0;" target="8">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="610" y="500" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Broker-&gt;R1#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0;exitY=0.71;entryX=0.5;entryY=0;" mermaidBaseValue="" id="14">
          <mxCell edge="1" parent="20" source="8" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0;exitY=0.71;entryX=0.5;entryY=0;" target="9">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="236" y="819" />
                <mxPoint x="236" y="844" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Broker-&gt;R2#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" mermaidBaseValue="" id="15">
          <mxCell edge="1" parent="20" source="8" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" target="10">
            <mxGeometry relative="1" as="geometry">
              <Array as="points" />
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Broker-&gt;Sim#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=1;exitY=0.67;entryX=0.5;entryY=0;" mermaidBaseValue="" id="16">
          <mxCell edge="1" parent="20" source="8" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=1;exitY=0.67;entryX=0.5;entryY=0;" target="11">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="743" y="819" />
                <mxPoint x="743" y="844" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
      </root>
    </mxGraphModel>
  </diagram>
</mxfile>

```;SwarmOrchestrator\&quot;]\n        UI[\&quot;DashboardUI (Tkinter)\&quot;]\n        State[\&quot;RobotState x5\&quot;]\n        Tracker --&gt;|robot id, x, y| Orch\n        UI &lt;--&gt;|callbacks| Orch\n        Orch &lt;--&gt; State\n    end\n\n    Broker((\&quot;MQTT broker&lt;br/&gt;Mosquitto :1883\&quot;))\n    Orch &lt;--&gt;|\&quot;commands / telemetry\&quot;| Broker\n\n    Broker &lt;--&gt; R1[\&quot;Nemo 1&lt;br/&gt;ESP32 firmware\&quot;]\n    Broker &lt;--&gt; R2[\&quot;Nemo 2 ... Nemo 5\&quot;]\n    Broker &lt;--&gt; Sim[\&quot;simulation.py&lt;br/&gt;(replaces camera + robots)\&quot;]&quot;,&#xa;  &quot;config&quot;: null&#xa;}" id="20">
          <mxCell connectable="0" parent="1" style="group;transparentBounds=1;editIcon=1;lockedGroup=0;groupPadding=10;" vertex="1">
            <mxGeometry as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="Dashboard (system/main.py)" mermaidId="n:Dashboard" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;verticalAlign=top;fillColor=light-dark(#ffffde,#1f2020);strokeColor=light-dark(#aaaa33,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Dashboard (system/main.py)" id="2">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;verticalAlign=top;fillColor=light-dark(#ffffde,#1f2020);strokeColor=light-dark(#aaaa33,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="434" width="525" x="250" y="140" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="VisionTracker&#xa;YOLO + ByteTrack" mermaidId="n:Tracker" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="VisionTracker&#xa;YOLO + ByteTrack" id="3">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="73" width="187" x="35" y="45" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="SwarmOrchestrator" mermaidId="n:Orch" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="SwarmOrchestrator" id="4">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="198" x="156" y="187" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="DashboardUI (Tkinter)" mermaidId="n:UI" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="DashboardUI (Tkinter)" id="5">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="218" x="272" y="55" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="RobotState x5" mermaidId="n:State" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="RobotState x5" id="6">
          <mxCell parent="2" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="160" x="42" y="355" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="x , y coordinates" mermaidId="e:Tracker-&gt;Orch#0" mermaidBaseStyle="curved=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.22;entryY=0;" mermaidBaseValue="robot id, x, y" id="17">
          <mxCell edge="1" parent="2" source="3" style="curved=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.22;entryY=0;" target="4">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="128" y="153" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:UI-&gt;Orch#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.78;entryY=0;" mermaidBaseValue="callbacks" id="18">
          <mxCell edge="1" parent="2" source="5" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.78;entryY=0;" target="4">
            <mxGeometry relative="1" as="geometry">
              <Array as="points" />
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Orch-&gt;State#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.2;exitY=1;entryX=0.5;entryY=0;" mermaidBaseValue="" id="19">
          <mxCell edge="1" parent="2" source="4" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.2;exitY=1;entryX=0.5;entryY=0;" target="6">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="122" y="276" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="Webcam" mermaidId="n:Camera" mermaidBaseStyle="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Webcam" id="7">
          <mxCell parent="20" style="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="90" width="90" x="93" y="10" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="MQTT broker&#xa;Mosquitto :1883" mermaidId="n:Broker" mermaidBaseStyle="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="MQTT broker&#xa;Mosquitto :1883" id="8">
          <mxCell parent="20" style="ellipse;html=1;aspect=fixed;strokeWidth=1;whiteSpace=wrap;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="144" width="144" x="397" y="650" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="Nemo 1&#xa;ESP32 firmware" mermaidId="n:R1" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Nemo 1&#xa;ESP32 firmware" id="9">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="73" width="172" x="150" y="869" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="Nemo 2 ... Nemo 5" mermaidId="n:R2" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="Nemo 2 ... Nemo 5" id="10">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="54" width="195" x="372" y="879" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="simulation.py&#xa;(replaces camera + robots)" mermaidId="n:Sim" mermaidBaseStyle="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" mermaidBaseValue="simulation.py&#xa;(replaces camera + robots)" id="11">
          <mxCell parent="20" style="html=1;whiteSpace=wrap;strokeWidth=1;fillColor=light-dark(#ECECFF,#1f2020);strokeColor=light-dark(#9370DB,#cccccc);fontColor=light-dark(#333333,#cccccc);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontSize=16;" vertex="1">
            <mxGeometry height="73" width="253" x="617" y="869" as="geometry" />
          </mxCell>
        </UserObject>
        <UserObject label="video" mermaidId="e:Camera-&gt;Tracker#0" mermaidBaseStyle="curved=1;dashed=1;dashPattern=2 3;fixDash=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" mermaidBaseValue="video" id="12">
          <mxCell edge="1" parent="20" source="7" style="curved=1;dashed=1;dashPattern=2 3;fixDash=1;startArrow=none;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" target="3">
            <mxGeometry relative="1" as="geometry">
              <Array as="points" />
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="commands / telemetry" mermaidId="e:Orch-&gt;Broker#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.82;exitY=1;entryX=0;entryY=0.36;" mermaidBaseValue="commands / telemetry" id="13">
          <mxCell edge="1" parent="20" source="4" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);html=1;fontSize=16;labelBackgroundColor=light-dark(#E8E8E88D,#2a2a2a8D);fontFamily=Trebuchet MS,Verdana,Arial,sans-serif;fontColor=light-dark(#333333,#cccccc);exitX=0.82;exitY=1;entryX=0.5;entryY=0;entryDx=0;entryDy=0;" target="8">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="610" y="500" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Broker-&gt;R1#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0;exitY=0.71;entryX=0.5;entryY=0;" mermaidBaseValue="" id="14">
          <mxCell edge="1" parent="20" source="8" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0;exitY=0.71;entryX=0.5;entryY=0;" target="9">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="236" y="819" />
                <mxPoint x="236" y="844" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Broker-&gt;R2#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" mermaidBaseValue="" id="15">
          <mxCell edge="1" parent="20" source="8" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=0.5;exitY=1;entryX=0.5;entryY=0;" target="10">
            <mxGeometry relative="1" as="geometry">
              <Array as="points" />
            </mxGeometry>
          </mxCell>
        </UserObject>
        <UserObject label="" mermaidId="e:Broker-&gt;Sim#0" mermaidBaseStyle="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=1;exitY=0.67;entryX=0.5;entryY=0;" mermaidBaseValue="" id="16">
          <mxCell edge="1" parent="20" source="8" style="curved=1;startArrow=block;startSize=7;endArrow=block;endSize=7;strokeColor=light-dark(#333333,#cccccc);exitX=1;exitY=0.67;entryX=0.5;entryY=0;" target="11">
            <mxGeometry relative="1" as="geometry">
              <Array as="points">
                <mxPoint x="743" y="819" />
                <mxPoint x="743" y="844" />
              </Array>
            </mxGeometry>
          </mxCell>
        </UserObject>
        <mxCell id="5KTtFhjw3vfyjVOKXgGX-21" connectable="0" parent="16" style="edgeLabel;html=1;align=center;verticalAlign=middle;resizable=0;points=[];" value="commands / telemetry" vertex="1">
          <mxGeometry relative="1" x="0.0621" y="-1" as="geometry">
            <mxPoint as="offset" />
          </mxGeometry>
        </mxCell>
      </root>
    </mxGraphModel>
  </diagram>
</mxfile>

````

| Component          | File                                | Role                                                                                                                                                                      |
| :----------------- | :---------------------------------- | :------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| **Orchestrator**   | `system/main.py`                    | Entry point. Creates the other parts and connects them with callbacks. Also runs the formation solver (Hungarian algorithm) and a small HTTP server for remote snapshots. |
| **Vision tracker** | `system/vision/tracker.py`          | Reads the camera, runs YOLO with ByteTrack, decides which track is which robot, and converts positions to the shared frame.                                               |
| **MQTT manager**   | `system/network/mqtt_manager.py`    | Wraps `paho-mqtt`. Handles the robot handshake and turns incoming messages into telemetry callbacks.                                                                      |
| **Dashboard UI**   | `system/ui/dashboard.py`            | Tkinter window. Contains no logic: each user action calls `on_command(robot_id, param, value)`.                                                                           |
| **Robot state**    | `system/core/robot.py`              | `RobotState` dataclass (what the dashboard knows about each robot) and `ControlState` enum (control modes).                                                               |
| **Firmware**       | `system/MQTT_Async_Nemo_Protected/` | Arduino sketch for the ESP32: Wi-Fi, MQTT, compass, control loops, ESC protection.                                                                                        |
| **Simulator**      | `system/simulation.py`              | Pygame copy of the pool and robots. It speaks the same MQTT topics, so the dashboard cannot tell the difference.                                                          |

---

## 4. Setup

Steps 4.1 and 4.2 run the whole software chain on one computer, with the simulator in place of the camera and robots. This takes about 5 minutes and needs no hardware, so it is the best way to start. Steps 4.3 to 4.6 add the real robots.

### 4.1 Install the software

**MQTT broker** (macOS with Homebrew; on Linux use `sudo apt install mosquitto`):

```bash
brew install mosquitto
```

```bash
brew services start mosquitto
```

**Python packages** (Python 3.10 or newer):

```bash
cd Aetherius
python3 -m venv venv
source venv/bin/activate          # Windows: venv\Scripts\activate
pip install -r system/requirements.txt
cd system
```

### 4.2 Try it in simulation

1. Start the simulator (first terminal, from `system/`):
   ```bash
   python simulation.py
   ```
2. Start the dashboard in simulation mode (second terminal, from `system/`, with the venv activated):
   ```bash
   python main.py --sim
   ```
   `--sim` turns off the camera and YOLO. The simulator publishes the robot positions instead.
3. Click **Connect** in the _Swarm_ panel. The broker defaults to `localhost:1883`.
4. Select a robot card, then raise the **Level** slider (motor power, 0–100).
5. Click somewhere on the video area: the robot goes there (POSITION mode).
6. Try the **Formation** tab: place targets and send a shape to the whole swarm.

> The robots only move well with tuned PID gains. If a robot does nothing or spins in circles, open **Advanced tuning (PID)** and set the gains (see [7.3](#73-control-modes)).

### 4.3 Network

All devices must be on the **same Wi-Fi network**: the computer running the broker and the dashboard, and the 5 robots.

1. Start Mosquitto on the computer, and allow connections from other machines. Mosquitto 2.x only listens on localhost by default. Add these two lines to its config file:
   ```text
   listener 1883
   allow_anonymous true
   ```
2. Find the computer's IP address (for example `192.168.0.100`). The robots need it.

### 4.4 Flash the robots

1. Install the [Arduino IDE](https://www.arduino.cc/en/software) and the **ESP32 board package** (Espressif).
2. Install the libraries: `AsyncMqttClient` (and its dependency `AsyncTCP`), `ESP32Servo`, `LSM303` (Pololu). `WiFi`, `Wire`, `Ticker` and `ArduinoOTA` come with the ESP32 package.
3. In `system/MQTT_Async_Nemo_Protected/`, copy `secrets.example.h` to `secrets.h` and fill in `ssid`, `password` and `mqtt_server` (the computer's IP).
4. Open `MQTT_Async_Nemo_Protected.ino`, select your ESP32 board and port, and upload.

The same firmware goes on every robot. A robot gets its identity at runtime, from its MAC address (see [6.1](#61-handshake-how-a-robot-gets-its-identity)).

Wiring used by the firmware: ESCs on **GPIO 25, 26, 32**; compass on **I²C SDA 21 / SCL 22**.

### 4.5 Register the robots in `config.json`

```json
{
  "network": { "broker_ip": "localhost", "broker_port": 1883 },
  "frame": { "width": 640, "height": 360 },
  "robots": {
    "EC:E3:34:79:A9:6C": { "id": "Nemo3", "calib": [-1359, 228, 3860, 3655] }
  }
}
```

- **`robots`**: one line per robot, in the form MAC address → `id` and `calib`. To find a board's MAC address, power it on with the dashboard running: an unknown robot is logged as `Unknown robot connection attempt (MAC: ...)`. You can also read it in the Arduino serial monitor.
- **`calib`**: compass calibration `[x_offset, y_offset, x_scale, y_scale]`. You do not need to compute it by hand: use **Calibrate compass** in the dashboard (see [5](#5-using-the-dashboard)). The result is saved in this file automatically, and the previous version is kept as `config.json.bak`.
- **`network`**: the dashboard and the simulator both read it. The dashboard runs on the same machine as the broker, so `localhost` is fine. You can also add `"snapshot_port"` (default 8080).
- **`frame`**: do not change it (see [6.2](#62-the-shared-coordinate-frame)).

### 4.6 Start a session with the real robots

1. Set up the **camera** above the pool, and make sure it is the computer's camera **index 0**. Otherwise, change `camera_index` in `system/vision/tracker.py`.
2. From `system/`, run `python main.py`, then click **Connect**.
3. **Power on the robots after the dashboard is connected.** Each robot says hello once at boot. If the dashboard is not listening at that moment, the robot stays "Unassigned" (see [Troubleshooting](#12-troubleshooting)).
4. Check that each robot card shows fresh **telemetry** and a **camera** detection.
5. Send the PID gains (**Advanced tuning**, with _Apply PID & Level to all robots_ checked), then raise **Level**.

**Emergency stop:** the red **STOP ALL** button, or the **Space** bar. Closing the dashboard also stops every robot.

---

## 5. Using the dashboard

**Main Dashboard tab**

| Area                      | What it does                                                                                                                                                                                                                                                                                                                                    |
| :------------------------ | :---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Robot cards**           | One card per robot: current mode, whether the camera sees it, and whether telemetry is fresh. Click a card to select that robot.                                                                                                                                                                                                                |
| **Robot Control**         | Commands for the selected robot. The **round dial** sends a direction of travel (DIRECTION mode). The **rotation slider** turns the robot to a heading (ORIENTATION mode). **Cap control** sets the heading to hold while moving. **Level** sets motor power (0–100). **STOP** stops the robot, and **Calibrate compass** starts a calibration. |
| **Telemetry**             | Live values from the robot: heading, direction of travel, motor commands M1–M3, and position.                                                                                                                                                                                                                                                   |
| **Advanced tuning (PID)** | The gains of the three loops, sent with **OK**. With _Apply PID & Level to all robots_ checked, they go to every robot.                                                                                                                                                                                                                         |
| **Video & Targeting**     | Annotated camera view. Green boxes are robots that are kept, grey boxes are detections that are ignored. **Click** to send the selected robot to that point (POSITION mode). **Record pictures** saves every frame and **Snapshot** saves the next one, both to `Pic/`. These pictures are used to train the model.                             |
| **Swarm**                 | MQTT broker address and **Connect**.                                                                                                                                                                                                                                                                                                            |

**Formation tab**

- **Manual Shape**: drag each numbered robot to where it should go, then click **Send Shape**. Each robot goes to its own marker.
- **Optimized Shape**: click one target per robot, without saying which robot goes where, then click **Send Optimized Shape**. The dashboard picks the assignment with the **Hungarian algorithm**, using squared distances so that robots keep their order and do not cross paths. Right-click moves a target.

**Compass calibration.** Do it once per robot, on the water, whenever headings look wrong. The robot spins slowly on the spot for 20 s and records the compass minimum and maximum values. It then sends the result back, and the dashboard saves it in `config.json`. If the robot did not really turn, the calibration fails with a message.

**Remote snapshot.** A phone on the same Wi-Fi can open `http://<computer-ip>:8080/snapshot` to save a picture. This is handy to trigger shots while standing next to the pool, for example with an iPhone Shortcut.

---

## 6. How it works

### 6.1 Handshake: how a robot gets its identity

All robots run the same firmware, so a robot does not know its name when it boots:

```mermaid
sequenceDiagram
    participant R as Robot (ESP32)
    participant B as Broker
    participant D as Dashboard
    R->>B: Swarm/Hello  "EC:E3:34:79:A9:6C"
    B->>D: Swarm/Hello
    D->>D: look up MAC in config.json
    D->>B: Init/EC:E3:34:79:A9:6C  "Nemo3,-1359,228,3860,3655"
    B->>R: Init/<MAC>
    R->>R: name = Nemo3, apply calibration, subscribe to Nemo3/#
```

### 6.2 The shared coordinate frame

All positions use **one frame: 640×360** (`"frame"` in `config.json`). It has the same 16:9 ratio as the camera, and 1 unit equals 2 camera pixels. The tracker, the video click, the formation canvases and the simulator all use it. Robot positions and targets travel in these units.

Changing the frame changes what "1 unit" means for the robots. You would then have to retune the position gains (`Kp3`, `Kd3`), `max_speed`, and the firmware constants `JUMP_MARGIN` and `MIN_MOVE`. **Leave it at 640×360.**

Angles: the compass heading is in **degrees, 0–360**. `computed_direction` is in **radians**.

### 6.3 Safety layers in the firmware

These protections exist because the hardware was damaged before. Do not remove them without a good reason.

- **MQTT watchdog**: no message for 1 s → STOP.
- **ESC protection** on every command: a maximum amplitude (`max_cmd`, default 70), a deadband near neutral, a **reversal guard** (ramp down to neutral and wait 200 ms before changing direction), and a **slew-rate limit** (`slew_rate`, default 200 units/s).
- **Outlier rejection** on camera positions: a jump faster than `max_speed` (default 150 units/s) is ignored. After 5 rejections in a row, the robot accepts the new position, for example when someone moved it by hand. The counter is published on `pos_rejected`.
- **PID hygiene**: angle wrapping, anti-windup, filtered derivative and no derivative kick (see [7.9](#79-safety-rules-shared-by-all-the-pids)).

---

## 7. Motion control

This part explains how a robot turns a command from the dashboard into thruster commands. All of it runs in the firmware (`loop()` and `updatePositionLoop()` in the `.ino` file), and `simulation.py` copies it.

### 7.1 The robot and its thrusters

A NEMO robot floats and moves with **3 degrees of freedom**: 2 translations on the water surface and 1 rotation around its vertical axis. It has a round body and three arms 120° apart, with one thruster on each arm. Three thrusters are the minimum needed to control all 3 degrees of freedom independently.

The firmware builds every movement from two simple motions:

**Rotation on the spot.** All three thrusters push with the same force in the same direction. The forces cancel out as translation and only make a torque:

$$F_1 = F_2 = F_3 = u$$

**Translation without rotation.** To move in a direction $\theta$, measured in the robot's own frame (fixed to its arms, not to the pool):

$$
\begin{cases}
F_1 = \dfrac{2}{\sqrt{3}} \cos\theta \\[6pt]
F_2 = -\dfrac{1}{\sqrt{3}} \left( \cos\theta + \sqrt{3}\,\sin\theta \right) \\[6pt]
F_3 = -\dfrac{1}{\sqrt{3}} \left( \cos\theta - \sqrt{3}\,\sin\theta \right)
\end{cases}
$$

These three forces always add up to zero ($F_1 + F_2 + F_3 = 0$), so they make no torque and the robot does not turn.

**Both at once.** The equations are linear, so the firmware simply adds them: the translation forces for $\theta$, plus the same rotation term $u$ on each thruster. The heading controller produces $u$ (see below).

### 7.2 From forces to ESC commands

The ESCs take a servo-style command between 0 and 180, where **90 is neutral** (1500 µs). Each force goes through the same chain in every mode:

```mermaid
flowchart LR
    F["Force F<sub>i</sub>"] --> K["Scale<br/>90 + F<sub>i</sub> · 90·√3/2"]
    K --> L["× power<br/>level, or speed in POSITION"]
    L --> P["ESC protection<br/>see 6.3"]
    P --> M["ESC → thruster i"]
```

1. **Scale.** $M_i = 90 + F_i \cdot \frac{90\sqrt{3}}{2}$. A pure translation at full force reaches the full range (±90 around neutral).
2. **Power.** The offset from neutral is multiplied by `level` (0–1, sent by the dashboard as 0–100). In POSITION mode it is multiplied by the speed computed by the position loop instead.
3. **ESC protection.** Amplitude limit (`max_cmd`), deadband, reversal guard and slew-rate limit, described in [6.3](#63-safety-layers-in-the-firmware). The values published on `M1` `M2` `M3` are the commands after this step, so the telemetry shows what the ESCs really receive.

The rotation term $u$ goes through the same multiplication by `level` (or speed). The heading correction is therefore weaker at low power, and **disappears when the power is 0**.

### 7.3 Control modes

The `state` topic selects the mode. Python uses the names (`ControlState` in `core/robot.py`), and the firmware uses the numbers.

| `state` | Name        | What the robot does                                                                                   | Sensors used     | Gains used                                                      |
| :-----: | :---------- | :---------------------------------------------------------------------------------------------------- | :--------------- | :-------------------------------------------------------------- |
|    0    | DIRECTION   | Moves in the direction `desired_direction` (degrees) while holding the heading `desired_orientation`. | Compass          | `Kp1 Ki1 Kd1`                                                   |
|    1    | ORIENTATION | Turns on the spot to the heading `desired_rotation`.                                                  | Compass          | `Kp1 Ki1 Kd1`                                                   |
|    2    | POSITION    | Goes to (`desired_x_pos`, `desired_y_pos`) while holding the heading `desired_orientation`.           | Compass + camera | Heading `Kp1 Ki1 Kd1`, direction `Kp2 Ki2 Kd2`, speed `Kp3 Kd3` |
|    3    | STOP        | All thrusters at neutral. This is the default at boot and after an MQTT timeout.                      | none             | none                                                            |
|    4    | CALIBRATE   | Spins and records the compass range (see [5](#5-using-the-dashboard)). Returns to STOP at the end.    | Compass          | none                                                            |

The loop runs **every 10 ms** (100 Hz): read the compass, compute the commands for the current mode, apply the ESC protection, write the outputs.

### 7.4 ORIENTATION: turn on the spot (state 1)

The simplest loop. The compass measures the heading, a PID compares it with `desired_rotation`, and the output $u$ goes to all three thrusters equally, so the robot only turns.

```mermaid
flowchart LR
    R["desired_rotation"] -->|"+"| S(("Σ"))
    S -->|"heading error<br/>wrapped to ±180°"| C["PID<br/>Kp1 Ki1 Kd1"]
    C -->|"u"| MIX["M1 = M2 = M3<br/>= 90 + u · level"]
    MIX --> ESC["ESC<br/>protection"]
    ESC --> ROB["Robot"]
    ROB --> COMP["Compass"]
    COMP -->|"− measured_orientation"| S
```

In this mode, $u$ is added **directly in command units** (not in force units as in the other modes). The same `Kp1` therefore has about 78 times (90·√3/2) less effect here than in DIRECTION or POSITION. Expect to need different `Kp1` values for this mode and for the two moving modes.

### 7.5 DIRECTION: move without the camera (state 0)

The robot translates in the fixed direction $\theta$ = `desired_direction`, and the heading loop keeps it from turning while it moves. Without that loop, any small difference between the thrusters, or a wave, would slowly rotate the robot, and its whole frame (and so its direction of travel) would rotate with it.

```mermaid
flowchart LR
    D["desired_direction θ"] --> MIX
    R["desired_orientation"] -->|"+"| S(("Σ"))
    S -->|"heading error"| C["PID<br/>Kp1 Ki1 Kd1"]
    C -->|"u"| MIX["Motor mixing<br/>F<sub>i</sub>(θ) + u"]
    MIX --> SC["Scale<br/>× level"]
    SC --> ESC["ESC<br/>protection"]
    ESC --> ROB["Robot"]
    ROB --> COMP["Compass"]
    COMP -->|"− measured_orientation"| S
```

Only the heading is closed-loop. The direction is **open-loop**: nothing measures where the robot really goes. `desired_direction` is an angle in the robot's frame, so the direction in the pool depends on the heading being held. This mode is useful for tests and for tuning the heading gains, because it does not need the camera.

### 7.6 POSITION: go to a point (state 2)

This mode uses two nested loops running at different rates.

- The **outer loop** runs only when a new camera position arrives (about 30 Hz). It decides **which way to push** ($\theta$) and **how hard** (speed).
- The **inner loop** runs every 10 ms. It is the heading loop of DIRECTION mode: it holds `desired_orientation` while the robot pushes in the direction chosen by the outer loop.

```mermaid
flowchart LR
    subgraph OUTER["Outer loop: on each new camera position, about 30 Hz"]
        direction LR
        T["Target<br/>desired_x_pos, desired_y_pos"] --> B["Bearing to target<br/>atan2"]
        T --> DIST["Distance to target"]
        B -->|"+"| S2(("Σ"))
        S2 -->|"direction error"| C2["PID<br/>Kp2 Ki2 Kd2"]
        C2 -->|"correction"| S3(("Σ"))
        B -->|"+ bearing"| S3
        S3 --> TH["θ = dir_theta"]
        DIST --> C3["PD<br/>Kp3 Kd3"]
        C3 --> SAT["Clamp to<br/>0 … level"]
        SAT --> SP["speed"]
    end

    subgraph INNER["Inner loop: every 10 ms"]
        direction LR
        R["desired_orientation"] -->|"+"| S1(("Σ"))
        S1 -->|"heading error"| C1["PID<br/>Kp1 Ki1 Kd1"]
        C1 -->|"u"| MIX["Motor mixing<br/>F<sub>i</sub>(θ) + u"]
        MIX --> SC["Scale<br/>× speed"]
        SC --> ESC["ESC<br/>protection"]
    end

    TH --> MIX
    SP --> SC
    ESC --> ROB["Robot"]
    ROB --> COMP["Compass"]
    COMP -->|"− measured_orientation"| S1
    ROB --> CAM["Camera + YOLO<br/>x_pos, y_pos"]
    CAM --> DIST
    CAM --> B
    CAM --> TRAV["Direction of travel<br/>computed_direction"]
    TRAV -->|"−"| S2
```

**Step by step, on each new camera position:**

1. **Bearing to the target.** The angle from the robot to the target, in the camera frame: `target_bearing = −atan2(Δy, Δx)`. The minus sign is there because the image's y axis points down.
2. **Measured direction of travel.** The angle of the robot's own displacement since the last anchor position, published as `computed_direction`. It is only updated once the robot has moved at least `MIN_MOVE` (2 units). Below that, camera noise would give a random angle, so the previous $\theta$ is kept. On the very first sample, the robot simply pushes straight towards the target.
3. **Direction PID.** The error is the angle between where the robot should go (the bearing) and where it really goes. The PID output is added to the bearing to give the push direction: `θ = bearing + PID(error)`.
4. **Speed PD.** The distance to the target gives the speed: `speed = level · clamp(Kp3·distance + Kd3·d(distance)/dt, 0, 1)`. Far from the target, the robot goes at full `level`. Close to it, the robot slows down. While the robot approaches, the derivative is negative, so `Kd3` brakes before the target and limits overshoot.

**Why the direction loop is needed.** The push direction $\theta$ is an angle in the **robot's frame**, but the bearing is measured in the **camera frame**. The angle between the two frames is not known: it depends on the heading held and on how the compass and the camera are placed. Without correction, the robot would push at the right angle in the wrong frame, and miss the target by that unknown angle. The direction loop measures the real path with the camera and closes the gap:

- With **P only**, a frame offset δ leaves a residual error of δ / (1 + Kp2). A larger `Kp2` shrinks it.
- With **I**, the integral learns the offset and removes it completely. It is bounded to ±90°.

**When the camera loses the robot.** If no new position arrives for **1 s**, the speed drops to 0 and the robot stops translating. The next position restarts the outer loop cleanly, without a derivative step. Positions that jump impossibly far are rejected first (see [6.3](#63-safety-layers-in-the-firmware)).

**Heading hold at the target.** The heading correction is multiplied by the speed like everything else (see [7.2](#72-from-forces-to-esc-commands)). When the robot reaches the target, or loses the camera, the speed goes to 0 and the heading is no longer held.

### 7.7 STOP and CALIBRATE (states 3 and 4)

- **STOP** sets the three commands to neutral (90). The ESC protection still applies, so the thrusters ramp down instead of stopping instantly. The robot enters STOP at boot, after an MQTT timeout of 1 s, and at the end of a calibration.
- **CALIBRATE** is not a control loop. All three thrusters push at `90 + calib_spin`, so the robot spins at a constant speed while the firmware records the compass minimum and maximum. After `calib_duration` seconds, it computes the offsets and scales, sends them on `calib_result`, and returns to STOP.

### 7.8 Tuning the gains

Start with every gain at 0 and tune **one loop at a time, from the inside out**. On the earlier version of the robots, real tests showed that the proportional gains have by far the largest effect, so begin with P only and add I or D only if a clear problem remains.

1. **Heading (`Kp1`)** in DIRECTION mode, at a moderate `level`. Raise `Kp1` until the robot holds its heading while moving, then back off if it starts to wobble. Watch `measured_orientation` in the telemetry.
2. **Direction of travel (`Kp2`, then `Ki2`)** in POSITION mode. Send the robot to points in different directions. If it reaches them along a curve, or always misses on the same side, raise `Kp2` and then add a little `Ki2`.
3. **Speed (`Kp3`, `Kd3`)** in POSITION mode. `Kp3` sets the distance at which the robot starts slowing down (full speed when `Kp3 · distance ≥ 1`). Add `Kd3` if it overshoots the target.

Tune in the simulator first. Its gains are not exactly the gains of the real robots, but it shows how each one acts.

### 7.9 Safety rules shared by all the PIDs

- **Angle wrapping.** Every angle error takes the shortest way round (−180° to +180°). Going from 355° to 5° is a +10° error, not −350°.
- **Anti-windup.** Each integral is bounded so that its contribution stays small: 0.5 force units for the heading in DIRECTION and POSITION, 30 command units in ORIENTATION, 90° for the direction of travel.
- **Reset on change.** A new gain, setpoint or mode clears the integrals and previous errors. The derivative is skipped on the next step, so a new setpoint does not cause a kick.
- **Filtered derivative** on the heading, because the compass is noisy.

---

## 8. MQTT reference

All robot topics have the form `<Name>/<param>`, for example `Nemo3/Kp1`. Every payload is a **number sent as text**, except the handshake and `calib_result`.

**Dashboard → robot**

| Topic                             | Value                                                                                    |
| :-------------------------------- | :--------------------------------------------------------------------------------------- |
| `state`                           | 0–4, see [7.3](#73-control-modes)                                                        |
| `level`                           | Motor power, **0–100**                                                                   |
| `Kp1` `Ki1` `Kd1`                 | Heading PID                                                                              |
| `Kp2` `Ki2` `Kd2`                 | Direction-of-travel PID (POSITION)                                                       |
| `Kp3` `Kd3`                       | Distance → speed PD (POSITION)                                                           |
| `desired_direction`               | Degrees (DIRECTION)                                                                      |
| `desired_rotation`                | Degrees (ORIENTATION)                                                                    |
| `desired_orientation`             | Heading to hold while moving, degrees                                                    |
| `desired_x_pos` `desired_y_pos`   | Target, in the 640×360 frame                                                             |
| `x_pos` `y_pos`                   | Current position from the camera. Always send `x` then `y`: a pair counts as one sample. |
| `max_cmd` `slew_rate` `max_speed` | ESC and outlier-rejection tuning (see [6.3](#63-safety-layers-in-the-firmware))          |
| `calib_duration` `calib_spin`     | Calibration length (s) and spin power                                                    |

**Robot → dashboard** (every 50 ms)

| Topic                  | Value                                             |
| :--------------------- | :------------------------------------------------ |
| `measured_orientation` | Compass heading, degrees 0–360                    |
| `computed_direction`   | Measured direction of travel, radians             |
| `M1` `M2` `M3`         | Commands actually sent to the ESCs (90 = neutral) |
| `pos_rejected`         | Total camera positions rejected as outliers       |
| `calib_progress`       | 0–100 %, during calibration only                  |
| `calib_result`         | `"xo,yo,xs,ys"` or `"FAIL,<reason>"`              |

**Handshake**: `Swarm/Hello` (robot → dashboard, payload = MAC) and `Init/<MAC>` (dashboard → robot, payload = `NemoX,cal1,cal2,cal3,cal4`).

---

## 9. The simulator

`simulation.py` simulates **every robot listed in `config.json`** in a 960×540 pool, with a wall in the middle that has an opening.

- **Same control code as the firmware.** `RobotPhysique.update_PID()` copies the robot's loops and motor mixing. `update_physics()` adds mass, inertia, and linear and angular water drag. It also handles collisions between robots and with the walls.
- It **replaces the camera**: it publishes `x_pos` / `y_pos` in the 640×360 frame. Run the dashboard with `--sim` so the two do not conflict.
- **Controls**: drag a robot with the mouse to move it (it keeps some speed when you let go). Click the `R1`, `R2`… buttons to turn a robot on or off. Press **R** to reset all positions.

The simulator copies the firmware by hand. **If you change the control code in the `.ino` file, make the same change in `simulation.py`**, otherwise the simulator stops being reliable.

---

## 10. Training a new vision model

The dashboard uses `system/best9.pt`, a YOLO11-nano model trained to recognise the 5 robots (`Nemo_Y`, `Nemo_T`, `Nemo_R`, `Nemo_B`, `Nemo_N`). Retrain it when you change the robots' look, the camera, or the lighting, or when detections become unreliable.

The full guide, written for beginners, is in **[vision_training/README.md](vision_training/README.md)**. In short:

1. Take pictures with **Record pictures** / **Snapshot**. They are saved in `system/Pic/`.
2. Pre-label them with the current model, then fix the labels by hand.
3. Split them into train / valid / test, then train (`4_train.py`).
4. Check the score (`5_test.py`, `evaluate.py`).
5. Copy the new `.pt` into `system/` and change `model_path` in `system/vision/tracker.py`.

The dataset (`vision_training/data/`, about 2 GB) is not in Git. Ask for a copy, or rebuild it.

---

## 11. Developer guide

**Rules of the codebase**

- **Callbacks, not direct calls.** The UI, vision and network modules do not know about each other. When you add a feature, expose a callback (`self.on_something`) and connect it in `SwarmOrchestrator._wire_events()` in `main.py`.
- **Numbers only on robot topics.** The firmware reads every payload as a `float`.
- **Keep the simulator in sync with the firmware** (see [9](#9-the-simulator)).
- **Run everything from `system/`.** `config.json` and `best9.pt` are opened with relative paths.

**Common tasks**

- Add a new command for the robots
  1. Add a widget in `ui/dashboard.py` that calls `self.on_command(robot_id, "my_param", value)`.
  2. Add `my_param` to `RobotState` in `core/robot.py` so the dashboard remembers it.
  3. In the firmware, add an `else if (String(topic) == robotName + "/my_param")` branch in `onMqttMessage()`.
  4. If it changes behaviour, add it to `simulation.py` as well.

- Change robot behaviour: edit `loop()` / `updatePositionLoop()` in the `.ino` file, copy the change into `update_PID()` in `simulation.py`, and test in the simulator before flashing.

- Add a robot: give it a new class in the vision model, then add one line in `config.json` (`"NemoN"`). The dashboard, the formation tools and the simulator create one entry per robot found in `config.json`.

- Update a robot without a cable: the firmware supports Arduino OTA, so a robot appears in the Arduino IDE port list under its name (`Nemo3`…). This has not been used much yet.
