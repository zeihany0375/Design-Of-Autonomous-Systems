"""Figures for B4-R1 synthetic evidence."""

import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from scenes import SMOOTH, profile


def render(out):
    def data(name):
        with (out/f"{name}.csv").open() as stream:
            return list(csv.DictReader(stream))

    def finish(fig, name):
        fig.tight_layout()
        fig.savefig(out/f"{name}.png",dpi=120)
        plt.close(fig)

    trace = data("decomposition_trace")
    fig,ax = plt.subplots(2,2,figsize=(11,7))
    for label in ("exact_heading_oracle","sampled_noise_free","jitter_only","full_oracle_bias","original"):
        rows = [r for r in trace if r["factor"]==label]
        ax[0,0].plot([float(r["stamp"])-1 for r in rows],
                     [float(r["heading_error_deg"]) for r in rows],label=label.replace("_"," "))
        ax[0,1].plot([float(r["x"]) for r in rows],[float(r["y"]) for r in rows],label=label)
    ax[0,0].set(xlabel="Time (s)",ylabel="Cumulative yaw error (°)")
    ax[0,0].legend(fontsize=8)
    ax[0,1].set(xlabel="x (m)",ylabel="y (m)",title="Archived two-lane-change replay")
    interval = [r for r in data("intervals") if r["trajectory"]=="two_changes" and
                11.29<float(r["end_s"])<11.52]
    for kind,label in (("truth_increment_rad","Reference"),("estimated_increment_rad","Estimate")):
        ax[1,0].step([float(r["end_s"]) for r in interval],
                     [np.rad2deg(float(r[kind])) for r in interval],where="pre",label=label)
    ax[1,0].axvline(11.4,color="black",linestyle=":",label="Rate transition")
    ax[1,0].set(xlabel="Source time (s)",ylabel="Encoder-interval yaw (°)")
    ax[1,0].legend()
    for name in SMOOTH:
        t=np.linspace(0,12,500)
        ax[1,1].plot(t,profile(name,t)[1],label=name.replace("smooth_",""))
    ax[1,1].set(xlabel="Time after stationary preamble (s)",ylabel="Reference yaw rate (rad/s)")
    ax[1,1].legend(ncol=2,fontsize=8)
    fig.suptitle("B4-R1 synthetic motion and error sources")
    finish(fig,"motion_and_error_sources")

    fig,ax=plt.subplots(2,2,figsize=(11,7))
    cal=data("calibration")
    for startup,offset in (("original",-.12),("long",.12)):
        for w in (1.,2.,3.,5.):
            rows=[r for r in cal if r["startup"]==startup and float(r["window_s"])==w and r["bias_first"]]
            if rows:
                ax[0,0].boxplot([1000*(float(r["bias_first"])-.018) for r in rows],
                                positions=[w+offset],widths=.18,manage_ticks=False)
    ax[0,0].set(xlabel="Calibration window (s)",ylabel="Startup bias residual (mrad/s)",
                title="Original startup (left), long preamble (right)",xticks=(1,2,3,5))
    sampling=data("sampling")
    for hz in (50,100,200,400):
        rows=[r for r in sampling if int(r["hz"])==hz and r["noise_model"]=="noiseless"
              and r["integration"]=="trap"]
        ax[0,1].plot([float(r["phase"]) for r in rows],[float(r["near_max_deg"]) for r in rows],
                     ".-",label=str(hz)+" Hz")
    ax[0,1].axhline(.5,color="black",linestyle=":")
    ax[0,1].set(xlabel="Fractional acquisition phase",ylabel="Maximum relative yaw error (°)")
    ax[0,1].legend()
    numerical=data("numerical")
    for method in ("left","right","trap"):
        for case,style in (("linear","o-"),("step","x--")):
            rows=[r for r in numerical if r["integration"]==method and r["case"]==case]
            ax[1,0].plot([int(r["hz"]) for r in rows],[float(r["rmse_deg"]) for r in rows],
                         style,label=f"{method}, {case}")
    ax[1,0].set(xlabel="IMU rate (Hz)",ylabel="Integral RMSE (°)",yscale="symlog",ylim=(0,.13))
    ax[1,0].legend(fontsize=8,ncols=2)
    rows=data("smooth")
    for method,style in (("M1","x"),("M2","o")):
        selected=[r for r in rows if r["method"]==method and float(r["window_s"])==2. and r["integration"]=="trap"]
        ax[1,1].plot([r["trajectory"].replace("smooth_","") for r in selected],
                     [float(r["position_mm"]) for r in selected],style,label=method)
    ax[1,1].set(ylabel="Smooth trajectory position RMSE (mm)")
    ax[1,1].legend()
    fig.suptitle("B4-R1 synthetic calibration, sampling and integration")
    finish(fig,"calibration_sampling_and_integration")

    from investigate import archive
    from replay import replay
    from scenes import phased, reference

    fig,axes = plt.subplots(2,2,figsize=(11,7))
    original = archive("two_changes",901)
    smooth, smooth_ref = phased("smooth_pair",2101,phase=.31,heading=.2)
    for column,(recording,ref,title) in enumerate((
        (original,reference("two_changes"),"Archived abrupt pair"),
        (smooth,smooth_ref,"Additional smooth pair"),
    )):
        axes[0,column].plot(*recording.targets[:,:2].T,"k:",label="Reference")
        for window,integration in ((2.,"trap"),(1.,"trap"),(2.,"left")):
            _,_,saved,_,_ = replay(recording,ref,window=window,integration=integration)
            epochs = [i for i,t in enumerate(recording.wheels) if t in saved]
            stamps = recording.wheels[epochs]
            pose = np.asarray([saved[t][0].pose for t in stamps])
            label = f"{window:g} s / {integration}"
            axes[0,column].plot(*pose[:,:2].T,label=label)
            axes[1,column].plot(stamps-1,np.linalg.norm(pose[:,:2]-recording.targets[epochs,:2],axis=1)*1000,
                                label=label)
        axes[0,column].set(xlabel="x (m)",ylabel="y (m)",title=title)
        axes[1,column].set(xlabel="Time (s)",ylabel="Position error (mm)")
        axes[0,column].legend(fontsize=8)
    fig.suptitle("B4-R1 synthetic trajectory comparisons")
    finish(fig,"trajectory_comparisons")
