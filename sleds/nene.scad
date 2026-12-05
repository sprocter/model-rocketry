/*Sled for mounting a Nene flight computer

--------------------------------------------------------------------------------
Copyright (C) 2026 Sam Procter

This program is free software: you can redistribute it and/or modify it under the terms of the GNU General Public License as published by the Free Software Foundation, either version 3 of the License, or (at your option) any later version.

This program is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for more details.

You should have received a copy of the GNU General Public License along with this program.  If not, see <https://www.gnu.org/licenses/>.
--------------------------------------------------------------------------------
*/

$fa = .1;
$fs = 0.04;

xiao_w = 17.9;
hsink_h = 3.4;

module mcu_and_buzzer(length) {
    xiao_l = 21-1.3;
    btwn_hdr = 12.7; // gap between header strips
    hsink_w = 7;
    buzzer_d = 12;
    
    led_notch_depth = 2.7;
    led_notch_dia = 9.7;
    
    wire_rout_l = 14.8;
    wire_rout_h = hsink_h / 2;

    difference(){
        cube([xiao_w,length,hsink_h]);
        cube([(xiao_w-btwn_hdr)/2,xiao_l,hsink_h]);
        translate([(xiao_w-(xiao_w-btwn_hdr)/2),0,0])
            cube([(xiao_w-btwn_hdr)/2,xiao_l,hsink_h]);
        translate([(xiao_w-hsink_w)/2,0,0])
            cube([hsink_w,xiao_l+7,hsink_h]); // +7 to extend the gap so we can route cables
        translate([(xiao_w)/2-1,xiao_l+buzzer_d/2+4,0]) // Shift the buzzer up 1mm to make room for led
            cylinder(h = hsink_h, d = buzzer_d);
        translate([xiao_w-led_notch_depth, length-led_notch_dia, 0])
            cube([led_notch_depth, led_notch_dia, led_notch_dia]);
        translate([xiao_w-6, 2.2, wire_rout_h]) // A bit of room to route cables
            cube([6, wire_rout_l, wire_rout_h]);
    }
    translate([0,-2,0])
        cube([xiao_w,2,hsink_h+1.2]); // 1.2mm = measured thickness of xiao pcb
}

module sensors_and_battery(length) {
    post_h = 8;
    post_w = 7;
    
    hex_slot_w = 5.2;
    tall_nut_h = 6.5;
    
    ridge_w = 4.5; // Measured. Calculating gives .2"=5.08mm, but that's way too big?
    ridge_h = 1.67; // Measured.
    
    arm_w = 6;
    arm_d = 25.4-post_w/2-2; // 1 inch = 25.4mm
    arm_h = 2;
    
    
    translate([0, length, 0]){
        difference() {
            union(){
                cube([xiao_w, post_w, post_h]);
                translate([(xiao_w-ridge_w)/2, 0, post_h]) // Microqwiic positioning ridge
                    cube([ridge_w, post_w, ridge_h]);
                translate([0, post_w, 0]) // arm to align / strengthen ism330dhcx
                    cube([arm_w, arm_d, arm_h]);
            }
            translate([0, 1, (post_h - tall_nut_h) / 2])
                cube([hex_slot_w, hex_slot_w, tall_nut_h]);
            translate([xiao_w-hex_slot_w, 1, (post_h - tall_nut_h) / 2])
                cube([hex_slot_w, hex_slot_w, tall_nut_h]);
            translate([xiao_w/2+ridge_w/2+3.7, post_w/2, 0])
                cylinder(h = 10, d=3);
            translate([xiao_w/2-ridge_w/2-3.7, post_w/2, 0])
                cylinder(h = 10, d=3);
            translate([arm_w/2, 25.4*.8+post_w/2, 0])
                cylinder(h = 10, d=3);
        }
    }
}

/*translate([9, -2, 4])
    rotate([270,0,0])
        #cylinder(h=75, d=24);*/


cord_hole_r = 3;

difference(){
    union(){
        l = 42;
        mcu_and_buzzer(l);
        sensors_and_battery(l);
    }
    translate([xiao_w/2, 100, cord_hole_r+1])
        rotate([90,0,0])
            cylinder(h = 100, r = cord_hole_r);
}