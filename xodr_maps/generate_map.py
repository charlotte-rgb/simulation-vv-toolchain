"""
Generate OpenDRIVE intersection map with configurable lane_width and turn_radius.
"""

import math


def generate_intersection_xodr(lane_width=3.5, turn_radius=10.0, shoulder_width=1.5):
    """
    Generate OpenDRIVE XML content for a 4-way intersection.

    Args:
        lane_width: Lane width in meters
        turn_radius: Turn radius for right turns in meters
        shoulder_width: Shoulder width in meters (defaults to 1.5m)

    Returns:
        str: OpenDRIVE XML content
    """
    # Calculate turn parameters
    # For a symmetric junction, all 90-degree turns should use the same radius
    # to perfectly connect roads that are offset from the center by that radius.
    curvature = 1.0 / turn_radius if turn_radius > 0 else 0.1
    turn_length = math.pi * turn_radius / 2.0

    # The intersection "gap" size is determined by the turn radius.
    # Each approach road stops at 'offset' distance from the center (0,0).
    offset = turn_radius
    intersection_size = 2.0 * offset

    # Lane connectivity note:
    # Our approach roads are oriented *towards* the intersection (the junction is at contactPoint="end").
    # Vehicles entering the junction use lane -1 (right side, same direction as reference line).
    # Vehicles leaving the junction travel *against* the reference line of the outgoing approach road,
    # which in OpenDRIVE corresponds to lane +1 on that outgoing road.
    connector_lane_link = '''<link>
                            <predecessor id="-1"/>
                            <successor id="1"/>
                        </link>'''

    xodr_template = f'''<?xml version="1.0" encoding="UTF-8"?>
<OpenDRIVE>
    <header revMajor="1" revMinor="4" name="Parametric Intersection" version="1.0" date="2026-01-11T12:00:00" north="0.0" south="0.0" east="0.0" west="0.0">
        <geoReference><![CDATA[+proj=tmerc +lat_0=0 +lon_0=0 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs]]></geoReference>
    </header>

    <!-- North Approach Road (ID=1) -->
    <road name="North Approach" length="100.0" id="1" junction="-1">
        <link>
            <successor elementType="junction" elementId="10"/>
        </link>
        <type s="0.0" type="town">
            <speed max="50" unit="km/h"/>
        </type>
        <planView>
            <geometry s="0.0" x="0.0" y="{100.0 + offset}" hdg="-1.5707963267948966" length="100.0">
                <line/>
            </geometry>
        </planView>
        <elevationProfile>
            <elevation s="0.0" a="0.0" b="0.0" c="0.0" d="0.0"/>
        </elevationProfile>
        <lanes>
            <laneSection s="0.0">
                <center>
                    <lane id="0" type="driving" level="false">
                        <link/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="yellow" width="0.13"/>
                    </lane>
                </center>
                <left>
                    <lane id="2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                    <lane id="1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                </left>
                <right>
                    <lane id="-1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                    <lane id="-2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- South Approach Road (ID=2) -->
    <road name="South Approach" length="100.0" id="2" junction="-1">
        <link>
            <successor elementType="junction" elementId="10"/>
        </link>
        <type s="0.0" type="town">
            <speed max="50" unit="km/h"/>
        </type>
        <planView>
            <geometry s="0.0" x="0.0" y="-{100.0 + offset}" hdg="1.5707963267948966" length="100.0">
                <line/>
            </geometry>
        </planView>
        <elevationProfile>
            <elevation s="0.0" a="0.0" b="0.0" c="0.0" d="0.0"/>
        </elevationProfile>
        <lanes>
            <laneSection s="0.0">
                <center>
                    <lane id="0" type="driving" level="false">
                        <link/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="yellow" width="0.13"/>
                    </lane>
                </center>
                <left>
                    <lane id="2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                    <lane id="1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                </left>
                <right>
                    <lane id="-1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                    <lane id="-2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- East Approach Road (ID=3) -->
    <road name="East Approach" length="100.0" id="3" junction="-1">
        <link>
            <successor elementType="junction" elementId="10"/>
        </link>
        <type s="0.0" type="town">
            <speed max="50" unit="km/h"/>
        </type>
        <planView>
            <geometry s="0.0" x="{100.0 + offset}" y="0.0" hdg="3.141592653589793" length="100.0">
                <line/>
            </geometry>
        </planView>
        <elevationProfile>
            <elevation s="0.0" a="0.0" b="0.0" c="0.0" d="0.0"/>
        </elevationProfile>
        <lanes>
            <laneSection s="0.0">
                <center>
                    <lane id="0" type="driving" level="false">
                        <link/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="yellow" width="0.13"/>
                    </lane>
                </center>
                <left>
                    <lane id="2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                    <lane id="1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                </left>
                <right>
                    <lane id="-1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                    <lane id="-2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- West Approach Road (ID=4) -->
    <road name="West Approach" length="100.0" id="4" junction="-1">
        <link>
            <successor elementType="junction" elementId="10"/>
        </link>
        <type s="0.0" type="town">
            <speed max="50" unit="km/h"/>
        </type>
        <planView>
            <geometry s="0.0" x="-{100.0 + offset}" y="0.0" hdg="0.0" length="100.0">
                <line/>
            </geometry>
        </planView>
        <elevationProfile>
            <elevation s="0.0" a="0.0" b="0.0" c="0.0" d="0.0"/>
        </elevationProfile>
        <lanes>
            <laneSection s="0.0">
                <center>
                    <lane id="0" type="driving" level="false">
                        <link/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="yellow" width="0.13"/>
                    </lane>
                </center>
                <left>
                    <lane id="2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                    <lane id="1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                </left>
                <right>
                    <lane id="-1" type="driving" level="false">
                        <link/>
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="solid" weight="standard" color="white" width="0.15"/>
                    </lane>
                    <lane id="-2" type="shoulder" level="false">
                        <link/>
                        <width sOffset="0.0" a="{shoulder_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- Junction Definition -->
    <junction name="Main Intersection" id="10">
        <!-- North connections -->
        <connection id="100" incomingRoad="1" connectingRoad="101" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="101" incomingRoad="1" connectingRoad="102" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="102" incomingRoad="1" connectingRoad="103" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>

        <!-- South connections -->
        <connection id="103" incomingRoad="2" connectingRoad="104" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="104" incomingRoad="2" connectingRoad="105" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="105" incomingRoad="2" connectingRoad="106" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>

        <!-- East connections -->
        <connection id="106" incomingRoad="3" connectingRoad="107" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="107" incomingRoad="3" connectingRoad="108" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="108" incomingRoad="3" connectingRoad="109" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>

        <!-- West connections -->
        <connection id="109" incomingRoad="4" connectingRoad="110" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="110" incomingRoad="4" connectingRoad="111" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
        <connection id="111" incomingRoad="4" connectingRoad="112" contactPoint="start">
            <laneLink from="-1" to="-1"/>
        </connection>
    </junction>

    <!-- Junction Roads -->
    
    <!-- North to East (Right Turn) -->
    <road name="North to East Turn" length="{turn_length:.6f}" id="101" junction="10">
        <link>
            <predecessor elementType="road" elementId="1" contactPoint="end"/>
            <successor elementType="road" elementId="3" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="0.0" y="{offset}" hdg="-1.5707963267948966" length="{turn_length:.6f}">
                <arc curvature="{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- North to South (Straight) -->
    <road name="North to South Straight" length="{intersection_size:.1f}" id="102" junction="10">
        <link>
            <predecessor elementType="road" elementId="1" contactPoint="end"/>
            <successor elementType="road" elementId="2" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="0.0" y="{offset}" hdg="-1.5707963267948966" length="{intersection_size:.1f}">
                <line/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="broken" weight="standard" color="white" width="0.13"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- North to West (Left Turn) -->
    <road name="North to West Turn" length="{turn_length:.6f}" id="103" junction="10">
        <link>
            <predecessor elementType="road" elementId="1" contactPoint="end"/>
            <successor elementType="road" elementId="4" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="0.0" y="{offset}" hdg="-1.5707963267948966" length="{turn_length:.6f}">
                <arc curvature="-{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- South to West (Right Turn) -->
    <road name="South to West Turn" length="{turn_length:.6f}" id="104" junction="10">
        <link>
            <predecessor elementType="road" elementId="2" contactPoint="end"/>
            <successor elementType="road" elementId="4" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="0.0" y="-{offset}" hdg="1.5707963267948966" length="{turn_length:.6f}">
                <arc curvature="{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- South to North (Straight) -->
    <road name="South to North Straight" length="{intersection_size:.1f}" id="105" junction="10">
        <link>
            <predecessor elementType="road" elementId="2" contactPoint="end"/>
            <successor elementType="road" elementId="1" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="0.0" y="-{offset}" hdg="1.5707963267948966" length="{intersection_size:.1f}">
                <line/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="broken" weight="standard" color="white" width="0.13"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- South to East (Left Turn) -->
    <road name="South to East Turn" length="{turn_length:.6f}" id="106" junction="10">
        <link>
            <predecessor elementType="road" elementId="2" contactPoint="end"/>
            <successor elementType="road" elementId="3" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="0.0" y="-{offset}" hdg="1.5707963267948966" length="{turn_length:.6f}">
                <arc curvature="-{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- East to South (Right Turn) -->
    <road name="East to South Turn" length="{turn_length:.6f}" id="107" junction="10">
        <link>
            <predecessor elementType="road" elementId="3" contactPoint="end"/>
            <successor elementType="road" elementId="2" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="{offset}" y="0.0" hdg="3.141592653589793" length="{turn_length:.6f}">
                <arc curvature="{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- East to West (Straight) -->
    <road name="East to West Straight" length="{intersection_size:.1f}" id="108" junction="10">
        <link>
            <predecessor elementType="road" elementId="3" contactPoint="end"/>
            <successor elementType="road" elementId="4" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="{offset}" y="0.0" hdg="3.141592653589793" length="{intersection_size:.1f}">
                <line/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="broken" weight="standard" color="white" width="0.13"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- East to North (Left Turn) -->
    <road name="East to North Turn" length="{turn_length:.6f}" id="109" junction="10">
        <link>
            <predecessor elementType="road" elementId="3" contactPoint="end"/>
            <successor elementType="road" elementId="1" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="{offset}" y="0.0" hdg="3.141592653589793" length="{turn_length:.6f}">
                <arc curvature="-{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- West to North (Right Turn) -->
    <road name="West to North Turn" length="{turn_length:.6f}" id="110" junction="10">
        <link>
            <predecessor elementType="road" elementId="4" contactPoint="end"/>
            <successor elementType="road" elementId="1" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="-{offset}" y="0.0" hdg="0.0" length="{turn_length:.6f}">
                <arc curvature="{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- West to East (Straight) -->
    <road name="West to East Straight" length="{intersection_size:.1f}" id="111" junction="10">
        <link>
            <predecessor elementType="road" elementId="4" contactPoint="end"/>
            <successor elementType="road" elementId="3" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="-{offset}" y="0.0" hdg="0.0" length="{intersection_size:.1f}">
                <line/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="broken" weight="standard" color="white" width="0.13"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

    <!-- West to South (Left Turn) -->
    <road name="West to South Turn" length="{turn_length:.6f}" id="112" junction="10">
        <link>
            <predecessor elementType="road" elementId="4" contactPoint="end"/>
            <successor elementType="road" elementId="2" contactPoint="end"/>
        </link>
        <planView>
            <geometry s="0.0" x="-{offset}" y="0.0" hdg="0.0" length="{turn_length:.6f}">
                <arc curvature="-{curvature:.6f}"/>
            </geometry>
        </planView>
        <lanes>
            <laneSection s="0.0">
                <center><lane id="0" type="driving" level="false"><link/></lane></center>
                <right>
                    <lane id="-1" type="driving" level="false">
                        {connector_lane_link}
                        <width sOffset="0.0" a="{lane_width}" b="0.0" c="0.0" d="0.0"/>
                        <roadMark sOffset="0.0" type="none" weight="standard" color="white" width="0.0"/>
                    </lane>
                </right>
            </laneSection>
        </lanes>
    </road>

</OpenDRIVE>'''

    return xodr_template
