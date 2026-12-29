# Where desktop_check.py clicks on each runner's screen. Read a screenshot of the run and correct a point when a screen changed.
case $system-$CHECK in
  *-bots) export STEPS="wait 15; type hello; key enter; wait 40" ;;
  *-new) export STEPS="wait 5" PROJECT=crates/app/assets/tour/lamp ;;
esac
