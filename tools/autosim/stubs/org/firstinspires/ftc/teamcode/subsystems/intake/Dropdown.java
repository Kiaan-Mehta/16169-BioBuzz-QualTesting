package org.firstinspires.ftc.teamcode.subsystems.intake;
public class Dropdown { boolean down; long movedNs = 0; public int deploys = 0;
 public void deploy(){ if(!down){down=true; movedNs=System.nanoTime(); deploys++;} } public void stow(){ if(down){down=false; movedNs=System.nanoTime();} }
 boolean settled(){ return (System.nanoTime()-movedNs)/1e9 >= IntakeConstants.DROPDOWN_MOVE_SEC; }
 public boolean isDeployed(){ return down && settled(); } public boolean isStowed(){ return !down && settled(); } }
