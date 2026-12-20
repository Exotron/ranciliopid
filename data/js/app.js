const appCreatedEvent = new Event('appCreated')

const vueApp = Vue.createApp({
    data() {
        return {
            scale: {}, byWeight: false, grams: 36, retrySeconds: 5, savingScale: false, scaleMessage: '',
            parameters: [],
            parametersHelpTexts: [],
            isPostingForm: false,
            showPostSucceeded: false
        }
    },
    methods: {
        async saveScale() {
            this.savingScale = true
            this.scaleMessage = ''
            try {
                const goal = this.byWeight ? Math.round(this.grams * 100) : 0
                const response = await fetch('/bookoo', {
                    method: 'POST', body: new URLSearchParams({goal, retrySeconds: this.retrySeconds})
                })
                this.scaleMessage = response.ok ? 'Saved' : response.status === 409
                    ? 'Release the brew switch before saving.' : 'Could not save target.'
            } catch {
                this.scaleMessage = 'Connection lost. Check the saved target.'
            } finally {
                this.savingScale = false
            }
        },
        fetchParameters() {
            fetch("/parameters")
                .then(response => response.json())
                .then(data => {
                    this.parameters = data.sort((a,b) => a["position"] - b["position"])
                })
                .catch(err => console.log(err.messages))
        },
        postParameters() {
            //post parameter array the same as if it was posted from a form (the values are already updated
            //from the v-model bindings)
            var formBody = [];
            this.parameters.forEach(param => {
                var encodedKey = encodeURIComponent(param.name);
                var encodedValue = encodeURIComponent(param.value);
                formBody.push(encodedKey + "=" + encodedValue);
            });
            formBody = formBody.join("&");

            const requestOptions = {
                method: "POST",
                headers: {
                    'Content-Type': 'application/x-www-form-urlencoded',
                },
                cache: 'no-cache',
                body: formBody
            };
            this.isPostingForm = true
            fetch("/parameters", requestOptions)
                .then(response => 0)
                .catch(err => {
                    console.log(err.messages)
                    //TODO: show (red) error symbol
                })
                .finally(() => {
                    this.isPostingForm = false
                    //show checkmark, hide after timeout
                    this.showPostSucceeded = true
                    setTimeout(() => {
                        this.showPostSucceeded = false
                    }, 3000)

                    //refresh parameters to be shown
                    this.fetchParameters()
                })
        },
        fetchHelpText(paramName) {
            if (!(paramName in this.parametersHelpTexts)) {
                fetch("/parameterHelp/?param="+paramName)
                    .then(response => response.json())
                    .then(data => { this.parametersHelpTexts[paramName] = data['helpText'] })
            }
        },
        sectionName(sectionId) {
            const sectionNames = {
                0: 'PID Parameters',
                1: 'Temperature and Preinfusion',
                2: 'Brew Detection and Brew PID Parameters',
                3: 'Power Settings'
            }
            return sectionNames[sectionId]
        }
    },
    computed: {
        parameterSections() {
            return groupBy(this.parameters, "section")
        }
    },
    mounted() {
        this.fetchParameters()
        if (document.getElementById('bookoo')) {
            let lastGoal, lastRetry
            window.addEventListener('scaleUpdate', ({detail}) => {
                if (detail && detail.retrySeconds !== lastRetry) {
                    lastRetry = detail.retrySeconds
                    this.retrySeconds = lastRetry
                }
                if (detail && detail.goal !== lastGoal) {
                    lastGoal = detail.goal
                    this.byWeight = lastGoal > 0
                    if (lastGoal) this.grams = lastGoal / 100
                }
                this.scale = detail ? {...detail, live: true} : {status: 'Connection lost'}
            })
        }
    }
})

window.vueApp = vueApp
window.dispatchEvent(appCreatedEvent)
window.appCreated = true

/**
* Takes an array of objects and returns an object of arrays where the value of key is the same
*/
function groupBy(array, key) {
    const result = {}
    array.forEach(item => {
        if (!result[item[key]]) {
            result[item[key]] = []
    }
        result[item[key]].push(item)
    })
    return result
}

//Init Bootstrap Popovers
document.querySelector('body').addEventListener('click', function (e) {
    //if click was not on an opened popover (ignore those)
    if (!e.target.classList.contains("popover-header")) {
        //close popovers when clicking elsewhere
        if (e.target.parentElement.getAttribute("data-bs-toggle") != "popover") {
            document.querySelectorAll('[data-bs-toggle="popover"]').forEach(function(el) {
                var popover = bootstrap.Popover.getInstance(el);
                if (popover != null) {
                    popover.hide();
                }
            });
        } else {
            e.preventDefault();
            //create new popover
            var popover = bootstrap.Popover.getOrCreateInstance(e.target.parentElement);
            popover.show();
        }
    }
});
