"""V6 offline D-slot world with a shared first correction and independent branches."""
import numpy as np
from experiments import yaw_sequence as old


class RecoveryWorld(old.World):
    def __init__(self, cfg, case, shift):
        self.deadline = old.LIMIT
        self.post = np.zeros((old.LIMIT,4))
        super().__init__(cfg,case)
        target = old.START+self.first
        target[:2] += shift/np.sqrt(2)
        self.move(target,200)
        self.fork = self.snap()
        self.prefix = self.tr[:self.i].copy(),self.post[:self.i].copy()

    def branch(self, deadline):
        if deadline <= self.fork[1]:
            raise ValueError('deadline before fork')
        self.rewind(self.fork)
        self.deadline = deadline
        self.tr = np.zeros((deadline,19))
        self.post = np.zeros((deadline,4))
        self.tr[:self.i],self.post[:self.i] = self.prefix

    def step(self, cmd, free=False):
        # An acceptance at the deadline is legal. Only the next step is forbidden.
        if self.i >= self.deadline:
            self.stop = self.stop or 'timeout'
            return
        q,w,pen = old.yaw_step(self.m,self.d,self.ctl,self.spec,cmd,free)
        self.tr[self.i] = [*q,*cmd,*w,pen,free,*self.d.qfrc_applied[:3]]
        self.post[self.i] = self.d.qpos
        self.cmd = cmd
        self.i += 1
        if w[:3]@w[:3]>self.ctl['max_n']**2 or w[3:]@w[3:]>self.ctl['max_nm']**2:
            self.stop = 'load'

    def truth(self):
        q = self.post[:self.i]
        return np.column_stack((1000*q[:,0]+self.c['error_x'],1000*q[:,1]+self.c['error_y'],
                                1000*q[:,2],q[:,3]+self.c['yaw'],self.tr[:self.i,15]))

    def force_frames(self):
        from contact_sim.observation_queue import Frame
        zero = (self.tr[:100:5,8:14]+self.err[:20]).mean(axis=0)
        # Use the last four 5 ms samples whose 10 ms delay elapsed before this tick.
        last = ((self.i-11)//5)*5
        return [Frame('wrench',t//5,t,t+10,
                      tuple(map(float,self.tr[t,8:14]+self.err[t//5]-zero)),'B')
                for t in range(last-15,last+1,5)]
