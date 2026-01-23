#include "plugin.hpp"

using namespace simd;

struct ABC : Module {
    enum ParamId {
        A_PARAM,
        B_PARAM,
        C_PARAM,
        D_PARAM,
        E_PARAM,
        F_PARAM,
        PARAMS_LEN
    };
    enum InputId {
        A_INPUT,
        B_INPUT,
        C_INPUT,
        D_INPUT,
        E_INPUT,
        F_INPUT,
        INPUTS_LEN
    };
    enum OutputId {
        ABC_OUTPUT,
        DEF_OUTPUT,
        OUTPUTS_LEN
    };
    enum LightId {
        LIGHTS_LEN
    };

    dsp::TBiquadFilter<float_4> dcBlockFilter[2];
    bool dcBlockEnabled = true;
    bool normalizeAtoD = false;
    bool normalizeBtoE = false;
    bool normalizeCtoF = false;

    ABC() {
        config(PARAMS_LEN, INPUTS_LEN, OUTPUTS_LEN, LIGHTS_LEN);
        configParam(A_PARAM, 0.f, 1.f, 1.f, "Channel A Gain");
        configParam(B_PARAM, 0.f, 1.f, 1.f, "Channel B Gain");
        configParam(C_PARAM, 0.f, 1.f, 1.f, "Channel C Gain");
        configParam(D_PARAM, 0.f, 1.f, 1.f, "Channel D Gain");
        configParam(E_PARAM, 0.f, 1.f, 1.f, "Channel E Gain");
        configParam(F_PARAM, 0.f, 1.f, 1.f, "Channel F Gain");
        configInput(A_INPUT, "Channel A");
        configInput(B_INPUT, "Channel B");
        configInput(C_INPUT, "Channel C");
        configInput(D_INPUT, "Channel D");
        configInput(E_INPUT, "Channel E");
        configInput(F_INPUT, "Channel F");
        configOutput(DEF_OUTPUT, "Sum of D, E, F (and A, B, C if not connected)");
        configOutput(ABC_OUTPUT, "Sum of A, B, C");
    }

    void onSampleRateChange() override {
        float sampleRate = APP->engine->getSampleRate();

        // this doesn't work with floats below ~0.0004
        const float fc = std::max(0.0004, (30. / sampleRate));
        dcBlockFilter[0].setParameters(dsp::TBiquadFilter<float_4>::HIGHPASS, fc, 0.707, 1.0f);
        dcBlockFilter[1].setParameters(dsp::TBiquadFilter<float_4>::HIGHPASS, fc, 0.707, 1.0f);

        dcBlockFilter[0].reset();
        dcBlockFilter[1].reset();
    }

    void process(const ProcessArgs &args) override {

        float_4 abcInputs = float_4(inputs[A_INPUT].getVoltage() * params[A_PARAM].getValue(),
                                    inputs[B_INPUT].getVoltage() * params[B_PARAM].getValue(),
                                    inputs[C_INPUT].getVoltage() * params[C_PARAM].getValue(), 0.f);

        float_4 defInputs = float_4(
            inputs[D_INPUT].getNormalVoltage(normalizeAtoD * inputs[A_INPUT].getVoltage()) * params[D_PARAM].getValue(),
            inputs[E_INPUT].getNormalVoltage(normalizeBtoE * inputs[B_INPUT].getVoltage()) * params[E_PARAM].getValue(),
            inputs[F_INPUT].getNormalVoltage(normalizeCtoF * inputs[C_INPUT].getVoltage()) * params[F_PARAM].getValue(), 0.f);

        if (dcBlockEnabled) {
            abcInputs = dcBlockFilter[0].process(abcInputs);
            defInputs = dcBlockFilter[1].process(defInputs);
        }

        float abcSum = abcInputs[0] + abcInputs[1] + abcInputs[2];
        float defSum = defInputs[0] + defInputs[1] + defInputs[2];
        if (outputs[ABC_OUTPUT].isConnected()) {
            outputs[ABC_OUTPUT].setVoltage(abcSum);
            outputs[DEF_OUTPUT].setVoltage(defSum);

        } else if (outputs[DEF_OUTPUT].isConnected()) {
            outputs[DEF_OUTPUT].setVoltage(abcSum + defSum);
        }
    }

    json_t *dataToJson() override {
        json_t *rootJ = json_object();
        json_object_set_new(rootJ, "dcBlockEnabled", json_boolean(dcBlockEnabled));
        json_object_set_new(rootJ, "normalizeAtoD", json_boolean(normalizeAtoD));
        json_object_set_new(rootJ, "normalizeBtoE", json_boolean(normalizeBtoE));
        json_object_set_new(rootJ, "normalizeCtoF", json_boolean(normalizeCtoF));
        return rootJ;
    }

    void dataFromJson(json_t *rootJ) override {
        json_t *dcBlockEnabledJ = json_object_get(rootJ, "dcBlockEnabled");
        if (dcBlockEnabledJ) {
            dcBlockEnabled = json_is_true(dcBlockEnabledJ);
        }

        json_t *normalizeInputsJ = json_object_get(rootJ, "normalizeAtoD");
        if (normalizeInputsJ) {
            normalizeAtoD = json_is_true(normalizeInputsJ);
        }

        json_t *normalizeBtoEJ = json_object_get(rootJ, "normalizeBtoE");
        if (normalizeBtoEJ) {
            normalizeBtoE = json_is_true(normalizeBtoEJ);
        }

        json_t *normalizeCtoFJ = json_object_get(rootJ, "normalizeCtoF");
        if (normalizeCtoFJ) {
            normalizeCtoF = json_is_true(normalizeCtoFJ);
        }
    }
};

struct ABCWidget : ModuleWidget {
    ABCWidget(ABC *module) {
        setModule(module);
        setPanel(createPanel(asset::plugin(pluginInstance, "res/panels/ABC.svg")));

        addChild(createWidget<ScrewBlack>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, 0)));
        addChild(createWidget<ScrewBlack>(Vec(box.size.x - 2 * RACK_GRID_WIDTH, RACK_GRID_HEIGHT - RACK_GRID_WIDTH)));

        addParam(createParamCentered<Trimpot>(mm2px(Vec(6.791, 25.42)), module, ABC::A_PARAM));
        addParam(createParamCentered<Trimpot>(mm2px(Vec(6.791, 44.461)), module, ABC::B_PARAM));
        addParam(createParamCentered<Trimpot>(mm2px(Vec(6.791, 63.527)), module, ABC::C_PARAM));
        addParam(createParamCentered<Trimpot>(mm2px(Vec(18.203, 15.861)), module, ABC::D_PARAM));
        addParam(createParamCentered<Trimpot>(mm2px(Vec(18.216, 34.962)), module, ABC::E_PARAM));
        addParam(createParamCentered<Trimpot>(mm2px(Vec(18.216, 53.987)), module, ABC::F_PARAM));

        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(18.207, 73.181)), module, ABC::D_INPUT));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(6.809, 78.25)), module, ABC::A_INPUT));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(18.207, 84.6)), module, ABC::E_INPUT));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(6.809, 89.681)), module, ABC::B_INPUT));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(18.207, 96.02)), module, ABC::F_INPUT));
        addInput(createInputCentered<PJ301MPort>(mm2px(Vec(6.809, 101.1)), module, ABC::C_INPUT));

        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(18.207, 107.45)), module, ABC::DEF_OUTPUT));
        addOutput(createOutputCentered<PJ301MPort>(mm2px(Vec(6.798, 112.53)), module, ABC::ABC_OUTPUT));
    }

    void appendContextMenu(Menu *menu) override {
        ABC *abcModule = dynamic_cast<ABC *>(module);
        assert(abcModule);

        menu->addChild(new MenuSeparator());
        menu->addChild(createMenuLabel("Jumper Options"));
        menu->addChild(createBoolPtrMenuItem("DC Block", "", &abcModule->dcBlockEnabled));
        menu->addChild(createBoolPtrMenuItem("Normalize A to D", "", &abcModule->normalizeAtoD));
        menu->addChild(createBoolPtrMenuItem("Normalize B to E", "", &abcModule->normalizeBtoE));
        menu->addChild(createBoolPtrMenuItem("Normalize C to F", "", &abcModule->normalizeCtoF));
    }
};

Model *modelABC = createModel<ABC, ABCWidget>("ABC");