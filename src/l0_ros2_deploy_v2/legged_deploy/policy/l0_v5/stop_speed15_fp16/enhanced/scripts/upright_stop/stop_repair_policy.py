"""One optional entry point for the pre-existing Speed10 action adjustments."""

from pathlib import Path
import json
import math

from stop_repair_features import DIM, extract

ELIGIBLE_ACTIONS=frozenset({
    'L0_Approve_19_x2','L0_Thanks_20','L0_Excuse_7','L0_bow_3',
    'L0_sad_1','L0_fear_7_A','L0_crouch','L0_crouch_standup',
    'L0_caipanwu_A','L0_box_1_A','L0_yoga_X','L0_billiejean_D',
})


class StopRepairPolicy:
    """Select an existing adjustment from real state, with delivered STOP as fallback."""

    def __init__(self, predict, cutoff, mode='shadow', report=None):
        if mode not in ('shadow','active'):
            raise ValueError('Invalid Speed10 repair mode')
        if not 0 < cutoff < 1:
            raise ValueError('Invalid Speed10 selector threshold')
        self.predict=predict
        self.cutoff=math.log(cutoff/(1.-cutoff))
        self.mode=mode
        self.report=report

    def request(self, delivered, model, standing, message):
        if not message or message[0]!='plan' or len(message)!=10 or message[8] not in ELIGIBLE_ACTIONS:
            return delivered(model,standing,message)
        # Keep the worker's inherited braking path in both variants. The classifier
        # only decides whether to add the optional action-specific reference.
        generic=[*message[:8],'',-1]
        try:
            base=delivered(model,standing,generic)
            x=extract(*generic[1:6],base['rows'],base['support'],base['boundary'])
            logit,benefit=self.predict(x[None])
            if not (math.isfinite(logit) and math.isfinite(benefit)):
                raise ValueError('Invalid Speed10 selector score')
            adjust=logit>=self.cutoff
        except (RuntimeError,ValueError,TypeError,KeyError,FloatingPointError) as exc:
            if self.report is not None:
                self.report({'decision':'delivered_fallback','reason':str(exc)})
            return delivered(model,standing,message)
        if self.report is not None:
            self.report({'decision':'adjust' if adjust else 'keep','special_logit':float(logit),
                         'benefit_logit':float(benefit),'mode':self.mode})
        if adjust or self.mode=='shadow':
            return delivered(model,standing,message)
        return base


def from_rknn(folder, mode, report=None):
    from rknnlite.api import RKNNLite
    root=Path(folder)
    metadata=json.loads((root/'threshold.json').read_text())
    if metadata['features']!=DIM:
        raise ValueError('Incompatible Speed10 selector observations')
    engine=RKNNLite()
    if engine.load_rknn(str(root/'selector.rknn')) or engine.init_runtime(core_mask=RKNNLite.NPU_CORE_2, static_shape=True):
        engine.release()
        raise RuntimeError('Could not initialize Speed10 repair selector')

    def predict(features):
        output=engine.inference(inputs=[features],data_format=['nchw'])
        if not output or output[0].size!=2:
            raise ValueError('Missing Speed10 selector scores')
        return output[0].reshape(2)

    return StopRepairPolicy(predict,metadata['minimum_special_probability'],mode,report),engine
