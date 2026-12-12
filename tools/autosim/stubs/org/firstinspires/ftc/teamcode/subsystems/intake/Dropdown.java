package org.firstinspires.ftc.teamcode.subsystems.intake;
/** Sim dropdown: a timer like the real one, plus where it is in its swing (for the sim's geometry checks). */
public class Dropdown { boolean down; long movedNs = 0; public int deploys = 0;
 public void deploy(){ if(!down){down=true; movedNs=System.nanoTime(); deploys++;} } public void stow(){ if(down){down=false; movedNs=System.nanoTime();} }
 public void toggle(){ if (down) stow(); else deploy(); }
 boolean settled(){ return (System.nanoTime()-movedNs)/1e9 >= IntakeConstants.DROPDOWN_MOVE_SEC; }
 public boolean isDeployed(){ return down && settled(); } public boolean isStowed(){ return !down && settled(); }
 public boolean down(){ return down; }
 /** 0 = fully down, 1 = fully up, in between while it moves (as fast as DROPDOWN_MOVE_SEC says). */
 public double upness(){ double p = movedNs == 0 ? 1 : Math.min(1, (System.nanoTime()-movedNs)/1e9 / IntakeConstants.DROPDOWN_MOVE_SEC); return down ? 1 - p : (movedNs == 0 ? 1 : p); }
 public boolean moving(){ return movedNs != 0 && !settled(); } }
